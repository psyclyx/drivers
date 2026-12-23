//! Submission and completion, against a GPU that finishes at once.
#![allow(clippy::std_instead_of_core, missing_docs)]
use adreno::regs::{CP_ALWAYS_ON_COUNTER_LO, CP_RB_WPTR, GMU_SPTPRAC_PWR_CLK_STATUS, WRAPPER_BASE};
use adreno::{
    ChipId, Config, Controller, Globals, Microcode, Pages, Queue, Refused, SecureExit, SecureWorld,
    Stream, Table, Variant,
};
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use hw::time::Instant;
use hw::{Barrier, BusAddr, Clock, Diag, DmaBuffer, Fence, Mmio, Sleep, dma::HostDma};
use std::cell::Cell;
use std::future::{Future, Ready, ready};
use std::time::Duration;

/// Everything the GPU would answer with: the ring index last written, the
/// last fence, and the time.
#[derive(Default)]
struct Gpu {
    index: Cell<u32>,
    fence: Cell<u32>,
    now: Cell<u64>,
}

#[derive(Clone, Copy)]
struct Regs(&'static Gpu, usize);
impl Mmio for Regs {
    fn read32(&self, offset: usize) -> u32 {
        const STATUS: usize = WRAPPER_BASE + GMU_SPTPRAC_PWR_CLK_STATUS.offset;
        match self.1 + offset {
            o if o == CP_ALWAYS_ON_COUNTER_LO.offset => (self.0.now.get() * 192 / 10_000) as u32,
            STATUS => 8,
            _ => 0,
        }
    }
    fn write32(&self, offset: usize, value: u32) {
        if self.1 + offset == CP_RB_WPTR.offset {
            self.0.index.set(value);
        }
    }
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

/// Plain memory, or a page the GPU has just written.
enum Page {
    Plain(HostDma<Vec<u8>>),
    Shadow(&'static Gpu),
    Fence(&'static Gpu),
}
impl DmaBuffer for Page {
    fn bus_addr(&self) -> BusAddr {
        BusAddr(0)
    }
    fn len(&self) -> usize {
        0x9000
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        match self {
            Self::Plain(m) => m.read_bytes(offset, dst),
            Self::Shadow(gpu) => dst.copy_from_slice(&gpu.index.get().to_le_bytes()),
            // The word beside it belongs to the ladder's own fence.
            Self::Fence(_) if offset > 0 => dst.copy_from_slice(&0x0619_0001u32.to_le_bytes()),
            Self::Fence(gpu) => dst.copy_from_slice(&gpu.fence.get().to_le_bytes()),
        }
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        if let Self::Plain(m) = self {
            m.write_bytes(offset, src);
        }
    }
}

struct Host(&'static Gpu);
impl Clock for Host {
    fn now(&self) -> Instant {
        Instant::from_nanos(self.0.now.get())
    }
}
impl Sleep for Host {
    type Delay<'a> = Ready<()>;
    fn sleep(&self, d: Duration) -> Ready<()> {
        self.0.now.set(self.0.now.get() + d.as_nanos() as u64);
        ready(())
    }
}
impl Barrier for Host {
    fn fence(&self, _: Fence) {}
}
impl Diag for Host {}

struct Yes;
impl SecureWorld for Yes {
    fn open_aperture(&mut self) -> impl Future<Output = Result<(), Refused>> {
        ready(Ok(()))
    }
    fn load_zap(&mut self) -> impl Future<Output = Result<SecureExit, Refused>> {
        ready(Ok(SecureExit::ZapLoaded))
    }
}

fn table(n: u64) -> Table {
    Table {
        ttbr0: (0x10 + n) << 48 | (0x8000_0000 + n * 0x1000),
        tag: n as u32,
    }
}

fn datapath(c: &mut Criterion) {
    let gpu: &'static Gpu = Box::leak(Box::default());
    let host = Host(gpu);
    let plain = || Page::Plain(HostDma::new(vec![0; 0x9000], BusAddr(0)));
    let mut image = [0; 64];
    image[4..8].copy_from_slice(&0x1b0u32.to_le_bytes());
    let cfg = Config::for_chip(ChipId(0x0601_0900), Variant::Wrapper).unwrap();
    let pages = Pages {
        ring: plain(),
        shadow: Page::Shadow(gpu),
        fence: Page::Fence(gpu),
        microcode: plain(),
    };
    let code = Microcode::parse(&image).unwrap();
    let mut queue: Queue<_, 64> = Queue::new(cfg.chip, pages, &code, Globals::VENDOR_BASE, 0)
        .map_err(|e| e.0)
        .unwrap();
    let mut gpu_ctrl = Controller::new(Regs(gpu, 0), Regs(gpu, WRAPPER_BASE), cfg);
    let mut world = Yes;
    let start = gpu_ctrl.start(&host, &mut queue, table(0), &mut world);
    hw::hal::block_on(start, || {}).unwrap();
    let bell = gpu_ctrl.doorbell();
    let streams = [Stream {
        va: 0x1_0000_0000,
        dwords: 64,
    }];
    for (name, spaces) in [("submit+poll", 1), ("submit+poll, new space", 2)] {
        let mut n = 0;
        c.bench_function(name, |b| {
            b.iter(|| {
                n += 1;
                let point = queue
                    .submit(&host, &bell, table(n % spaces + 1), black_box(&streams))
                    .unwrap();
                gpu.fence.set(point.seqno as u32);
                queue.poll(&host).unwrap()
            });
        });
    }
}
criterion_group!(benches, datapath);
criterion_main!(benches);
