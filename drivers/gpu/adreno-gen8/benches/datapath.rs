//! Submission and completion, against a GPU that finishes at once. The model
//! brings the GPU up; after that nothing here is simulated.
#![allow(clippy::std_instead_of_core, missing_docs)]
#[path = "../tests/common/mod.rs"]
mod common;
use adreno_gen8::regs::CP_RB_WPTR_GC;
use adreno_gen8::{Controller, Microcode, Pages, Queue, Stream, Table};
use common::{BASE, CODE, Dma, LEVEL, Rest, World, config, gmu, power_up, space, windows, world};
use criterion::{Criterion, black_box, criterion_group, criterion_main};
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, dma::HostDma};
use sim::SimMmio;
use std::cell::Cell;

/// What the GPU would answer with once it runs.
#[derive(Default)]
struct Gpu {
    running: Cell<bool>,
    fence: Cell<u32>,
    index: Cell<u32>,
}

#[derive(Clone)]
struct Regs(&'static Gpu, SimMmio<adreno_gen8_model::Model>);
impl Mmio for Regs {
    fn read32(&self, offset: usize) -> u32 {
        if self.0.running.get() {
            return 0;
        }
        self.1.read32(offset)
    }
    fn write32(&self, offset: usize, value: u32) {
        if !self.0.running.get() {
            self.1.write32(offset, value);
        } else if offset == CP_RB_WPTR_GC.offset {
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

/// Simulated memory, and later plain memory or the page with the fence.
struct Page {
    gpu: &'static Gpu,
    sim: Dma,
    plain: HostDma<Vec<u8>>,
    fence: bool,
}
impl DmaBuffer for Page {
    fn bus_addr(&self) -> BusAddr {
        self.sim.bus_addr()
    }
    fn len(&self) -> usize {
        self.sim.len()
    }
    fn read_bytes(&self, offset: usize, dst: &mut [u8]) {
        if !self.gpu.running.get() {
            self.sim.read_bytes(offset, dst);
        } else if self.fence {
            dst.copy_from_slice(&self.gpu.fence.get().to_le_bytes());
        } else {
            self.plain.read_bytes(offset, dst);
        }
    }
    fn write_bytes(&mut self, offset: usize, src: &[u8]) {
        if self.gpu.running.get() {
            self.plain.write_bytes(offset, src);
        } else {
            self.sim.write_bytes(offset, src);
        }
    }
    fn sync_for_cpu(&self, offset: usize, len: usize) {
        if !self.gpu.running.get() {
            self.sim.sync_for_cpu(offset, len);
        }
    }
    fn sync_for_device(&self, offset: usize, len: usize) {
        if !self.gpu.running.get() {
            self.sim.sync_for_device(offset, len);
        }
    }
}

struct NoFence;
impl Barrier for NoFence {
    fn fence(&self, _: Fence) {}
}

fn datapath(c: &mut Criterion) {
    let gpu: &'static Gpu = Box::leak(Box::default());
    let s: &'static World = Box::leak(Box::new(world()));
    let page = |len: usize, fence| Page {
        gpu,
        sim: s.alloc(len, 4096),
        plain: HostDma::new(vec![0; len], BusAddr(0)),
        fence,
    };
    let pages = Pages {
        ring: page(0x8000, false),
        shared: page(0x1000, true),
        restore: page(0x1000, false),
        microcode: page(0x1000, false),
    };
    let file = adreno_gen8_model::microcode();
    let code = Microcode::parse(&file).unwrap();
    let mut queue: Queue<_, 64> = Queue::new(config().chip, pages, &code, BASE, 0)
        .map_err(|e| e.0)
        .unwrap();
    let mut firmware = gmu(s);
    let kernel = space(s, queue.globals(), 1, 0);
    power_up(s, &firmware, kernel);
    let mut ctrl = Controller::new(windows(&Regs(gpu, s.mmio())), config(), LEVEL);
    let mut rest = Rest { s, refuse: None };
    s.run(ctrl.start(s, &mut firmware, &mut queue, kernel, &mut rest))
        .unwrap();
    let bell = ctrl.doorbell();
    gpu.running.set(true);
    let streams = [Stream {
        va: CODE,
        dwords: 64,
    }];
    for (name, spaces) in [("submit+poll", 1), ("submit+poll, new space", 2)] {
        let mut n = 0;
        c.bench_function(name, |b| {
            b.iter(|| {
                n += 1;
                let table = Table {
                    ttbr0: 0x8000_0000 + (n % spaces) * 0x1000,
                    tag: 0,
                };
                let sent = queue
                    .submit(&NoFence, &bell, table, black_box(&streams))
                    .unwrap();
                gpu.fence.set(sent.point.seqno as u32);
                queue.poll(&NoFence).unwrap()
            });
        });
    }
}
criterion_group!(benches, datapath);
criterion_main!(benches);
