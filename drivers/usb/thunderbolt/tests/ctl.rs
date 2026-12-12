//! The control channel's sync primitives driven from a caller loop with no
//! executor, the rings' interrupts, and the ring programming.

mod common;

use common::*;
use hw::Mmio;
use thunderbolt::ctl::{Inbound, Sent};
use thunderbolt::ctrl::RingOptions;
use thunderbolt::regs::{REG_RING_INTERRUPT_BASE, REG_RX_RING_SIZE, REG_TX_RING_SIZE};
use thunderbolt::ring::{Dir, Ring};
use thunderbolt::wire::Route;
use thunderbolt::wire::ctl::{Address, Request, Space};
use thunderbolt_model::{ModelConfig, pci_config};

fn channel() -> World {
    let cfg = ModelConfig::default();
    let pci = pci_config(&cfg);
    let mut w = world(cfg);
    w.sim.run(w.nhi.init_pci(&w.sim, &pci)).unwrap();
    w.sim.run(w.nhi.reset(&w.sim)).unwrap();
    w.ctl.start(&w.sim, &mut w.nhi).unwrap();
    w
}

#[test]
fn submit_and_poll_without_an_executor() {
    let mut w = channel();
    let addr = Address::new(Space::Switch, 0, 0, 5).unwrap();
    let req = Request::Read {
        route: Route::ROOT,
        addr,
    };
    assert_eq!(w.ctl.submit(&w.sim, &req).unwrap(), Sent::Sent);
    w.sim.tick();
    let Some(Inbound::Answer(Ok(p))) = w.ctl.poll(&w.sim).unwrap() else {
        panic!("no answer");
    };
    assert_eq!(p.data().len(), 5);
    assert_eq!(
        p.address().unwrap().port,
        5,
        "the host router's NHI adapter"
    );
    assert_eq!(w.ctl.poll(&w.sim).unwrap(), None);
    // A late duplicate is a stray once the request is answered.
    assert_eq!(w.ctl.submit(&w.sim, &req).unwrap(), Sent::Sent);
    w.sim.tick();
    assert!(matches!(
        w.ctl.poll(&w.sim).unwrap(),
        Some(Inbound::Answer(Ok(_)))
    ));
}

#[test]
fn a_full_tx_ring_is_busy() {
    let mut w = channel();
    // An NHI that stops consuming (here: gone) leaves the frames posted;
    // the ring holds nine (size - 1) and then the channel is busy.
    w.sim.with_device(|m, _| m.vanish());
    let req = Request::NotifyAck { route: Route::ROOT };
    let sent = (0..12)
        .filter(|_| w.ctl.submit(&w.sim, &req).unwrap() == Sent::Sent)
        .count();
    assert_eq!(sent, 9);
    assert_eq!(w.ctl.submit(&w.sim, &req).unwrap(), Sent::Busy);
    w.ctl.stop(&mut w.nhi).unwrap();
    assert!(
        w.ctl.submit(&w.sim, &req).is_err(),
        "a stopped channel refuses"
    );
}

#[test]
fn rings_program_and_interrupt() {
    let mut w = channel();
    // Hop 0 is taken by the control channel.
    let mut dup = Ring::new(w.sim.mmio(), 0, Dir::Tx, w.sim.alloc(64, 4096), 4, true).unwrap();
    assert!(
        w.nhi
            .start_ring(&w.sim, &mut dup, RingOptions::default())
            .is_err()
    );
    // A data ring on hop 3, frame mode, MSI-X vector 2.
    let mut rx = Ring::new(w.sim.mmio(), 3, Dir::Rx, w.sim.alloc(64, 4096), 4, true).unwrap();
    let opts = RingOptions {
        frame: true,
        vector: Some(2),
        interval_ns: 128_000,
        ..RingOptions::default()
    };
    w.nhi.start_ring(&w.sim, &mut rx, opts).unwrap();
    let size: u32 = w.sim.mmio().read(REG_RX_RING_SIZE.at(3, 16)).raw();
    assert_eq!(size, 4, "frame mode: frame size 0 means 4096");
    // RX ring 3 is bit 12 + 3 of the enable register; TX ring 0 bit 0, RX ring 0 bit 12.
    let en: u32 = w.sim.mmio().read(REG_RING_INTERRUPT_BASE);
    assert_eq!(en, 1 | 1 << 12 | 1 << 15);
    assert_eq!(w.nhi.interrupt_mask(0), en);
    // Vector 2 for interrupt index 15: IVR register 1, bits 28..31.
    assert_eq!(w.sim.mmio().read32(0x38c44) >> 28, 2);
    assert_eq!(w.sim.mmio().read32(0x38c08), 500);
    // Poll mode masks it; done polling unmasks.
    w.nhi.mask_ring(&rx, true);
    assert_eq!(w.nhi.interrupt_mask(0) & 1 << 15, 0);
    w.nhi.mask_ring(&rx, false);
    assert_ne!(w.nhi.interrupt_mask(0) & 1 << 15, 0);
    w.nhi.stop_ring(&mut rx, opts).unwrap();
    assert_eq!(w.nhi.interrupt_mask(0) & 1 << 15, 0);
    assert_eq!(w.sim.mmio().read32(0x38c44) >> 28, 0);
    let tx_size: u32 = w.sim.mmio().read(REG_TX_RING_SIZE);
    assert_eq!(tx_size, 10);

    // A request raises the TX and RX ring-0 interrupts.
    let irq = w.nhi.irq_handle();
    let _ = irq.take_irq();
    let req = Request::Read {
        route: Route::ROOT,
        addr: Address::new(Space::Switch, 0, 0, 1).unwrap(),
    };
    w.ctl.submit(&w.sim, &req).unwrap();
    w.sim.tick();
    assert!(w.sim.irq_asserted());
    let i = irq.take_irq();
    assert!(i.has(0, Dir::Tx) && i.has(0, Dir::Rx) && !i.gone, "{i:?}");
    assert!(!w.sim.irq_asserted(), "read to clear");
    irq.take_ring_irq(0, Dir::Rx);
    assert!(w.ctl.rx_ring().has_completion());
}

#[test]
fn shutdown_masks_everything() {
    let mut w = channel();
    w.ctl.stop(&mut w.nhi).unwrap();
    w.nhi.shutdown(&w.sim);
    assert_eq!(w.nhi.interrupt_mask(0), 0);
    assert_eq!(w.nhi.state(), thunderbolt::ctrl::State::Stopped);
    let (tx, rx, frames) = w.ctl.into_buffers();
    assert_eq!(
        (hw::DmaBuffer::len(&tx), hw::DmaBuffer::len(&rx)),
        (160, 160)
    );
    assert_eq!(hw::DmaBuffer::len(&frames), thunderbolt::ctl::FRAMES_BYTES);
}
