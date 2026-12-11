//! The main control futures are `Send` when the caller's register, memory
//! and `Hal` types are (D5.4), checked at compile time over `NopHal` and
//! `HostDma`, and their sizes are what an embedder pinning them in a static
//! needs (the README records them: `cargo test --test futures -- --nocapture`).

use hw::dma::HostDma;
use hw::testing::assert_send;
use hw::{BusAddr, Mmio, NopHal, Segment};
use virtio::ctrl::{Config, Controller, Timeouts};
use virtio::error::Wait;
use virtio::pci::modern::Modern;
use virtio::ring::layout::{MODERN_ALIGN, SplitLayout};
use virtio::ring::split::SplitQueue;
use virtio::ring::{QueueOptions, exec_on};
use virtio::{PciId, PciKey, balloon, blk, console, gpu, net, rng, scsi};

/// A `Sync` register window that reads zero (as `hal-baremetal`'s
/// `VolatileMmio` is `Sync`; `ArrayMmio` is not, and a future holding `&M`
/// across a sleep is `Send` only if `M: Sync`).
#[derive(Clone, Copy)]
struct Bar;
impl Mmio for Bar {
    fn read32(&self, _: usize) -> u32 {
        0
    }
    fn write32(&self, _: usize, _: u32) {}
    fn read16(&self, _: usize) -> u16 {
        0
    }
    fn write16(&self, _: usize, _: u16) {}
    fn read8(&self, _: usize) -> u8 {
        0
    }
    fn write8(&self, _: usize, _: u8) {}
}

type D = HostDma<Vec<u8>>;
type Q = SplitQueue<D, Bar, u32, 16>;

fn buf(n: usize) -> D {
    HostDma::new(vec![0; n], BusAddr(0x10_0000))
}

#[test]
fn control_futures_are_send() {
    let hal = NopHal::<Bar, D>::new();
    let xport = Modern::new(Bar, 64, Bar, 0x1000, 4, Bar, Some((Bar, 0x100))).unwrap();
    let cfg = Config::for_pci(PciKey::new(PciId::new(0x1af4, 0x1042))).unwrap();
    let mut ctrl = Controller::new(xport, cfg).unwrap();
    let opts = QueueOptions::from_features(ctrl.features());
    let mut vq: Q = SplitQueue::new(
        16,
        buf(SplitLayout::size(16, MODERN_ALIGN)),
        MODERN_ALIGN,
        ctrl.notifier(0).unwrap(),
        opts,
    )
    .unwrap();
    let t = Timeouts::LINUX;
    let mut mem = buf(8192);
    let seg = [Segment::new(BusAddr(0x20_0000), 512)];
    let mut sizes: Vec<(&str, usize)> = Vec::new();
    macro_rules! check {
        ($name:literal, $fut:expr) => {{
            let f = $fut;
            assert_send(&f);
            sizes.push(($name, size_of_val(&f)));
        }};
    }
    check!("Controller::reset", ctrl.reset(&hal));
    check!("Controller::reset_queue", ctrl.reset_queue(&hal, 0));
    check!(
        "ring::exec_on",
        exec_on(&hal, &mut vq, 1, Wait::Request, t.request)
    );
    let xfer = blk::Transfer::new(blk::Request::In { sector: 0 }, &seg);
    check!(
        "blk::exec",
        blk::exec(
            &hal,
            &mut vq,
            &xfer,
            &blk::ReqBuf { offset: 0 },
            &mut mem,
            1,
            &t
        )
    );
    let cmd = net::ctrl::Command::new(0, 0, &[1]);
    check!(
        "net::ctrl::exec",
        net::ctrl::exec(&hal, &mut vq, &mut mem, &cmd, 1, &t)
    );
    let cdb = [0u8; 6];
    let req = scsi::Request::new(scsi::wire::Lun::new(0, 0).unwrap(), 1, &cdb);
    let sx = scsi::Transfer::new(req);
    check!(
        "scsi::exec",
        scsi::exec(
            &hal,
            &mut vq,
            &scsi::ReqBuf { offset: 0 },
            &mut mem,
            &sx,
            1,
            &t,
        )
    );
    let gx = gpu::Transfer::new(gpu::wire::Command::GetDisplayInfo);
    check!(
        "gpu::exec",
        gpu::exec(
            &hal,
            &mut vq,
            &gpu::CmdBuf { offset: 0 },
            &mut mem,
            &gx,
            1,
            &t
        )
    );
    check!("rng::read", rng::read(&hal, &mut vq, seg[0], 1, &t));
    let msg = console::control::device_ready(true);
    check!(
        "console::control::send",
        console::control::send(&hal, &mut vq, &mut mem, 0, &msg, 1, &t)
    );
    check!(
        "balloon::tell_host",
        balloon::tell_host(&hal, &mut vq, &mut mem, &[1, 2], 1, &t)
    );
    for (name, size) in &sizes {
        println!("{name}: {size} bytes");
    }
    // Small enough to pin in a static or keep on a boot stack.
    assert!(sizes.iter().all(|(_, s)| *s <= 1024), "{sizes:?}");
}
