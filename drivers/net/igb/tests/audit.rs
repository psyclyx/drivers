//! `probe`'s auditors over the igb bring-up and data path, and a
//! surprise-removal sweep over attach and bring-up.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (descriptor publish → `TDT`/`RDT`) is ordered by a `Fence::DmaWrite`.
//! * Syncs: every descriptor byte handed to the device is synced for it,
//!   and every write-back byte read (`DD`, length) is synced for the CPU.
//! * Gone: with the register block vanishing after any number of accesses,
//!   attach and bring-up end in an error of kind `Gone`, never a panic, a
//!   hang or a success built on all-ones reads.

mod common;

use common::*;
use hw::error::Kind;
use hw::time::{ms, s};
use igb::ctrl::{Controller, LinkEvent, RxMode};
use igb::regs::IGB;
use igb::rx::{Rx, RxQueue};
use igb::tx::TxQueue;
use igb_model::{IgbModel, ModelConfig};
use probe::fault::{Faulty, GoneAfter};
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{DMA_BASE, DmaBuffer, Sim};

/// Bring-up to a live link, then a transmitted frame reclaimed and a
/// received frame read back.
fn scenario() -> Vec<Stamped> {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(&f[..])
    );
    assert!(tx.reclaim(&sim, &h));
    let g = test_frame(200);
    let posted = posted_addrs(&bufs);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &g) else {
        panic!("no frame");
    };
    assert_eq!(frame_bytes(&bufs, &posted, &fr), g);
    // The buffer goes back to the ring, as a stack would.
    assert!(rx.post(posted[fr.slot.0 as usize]));
    rx.ring_doorbell(&sim);
    let _ = &mut ctrl;
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(IGB).span(t, from.saturating_sub(2), to));
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    let t = scenario();
    let c: Counters = Counters::of(&t);
    eprint!("{c}");
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, IGB).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "igb: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_and_data_path_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, IGB).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "igb: DMA accesses without cache maintenance");
}

/// Attach, bring up and configure over a register block that is gone after
/// `k` accesses, on `sim`. `Ok((link, n))`: the link event and the accesses
/// the run made; `Err(kind)`: how the driver reported the removal.
fn gone_after(sim: &S, k: u64) -> Result<(LinkEvent, u64), Kind> {
    let regs = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let kind = |e: igb::Error| e.kind();
    // Short bounds: every wait polls an all-ones register at worst.
    let mut cfg = config();
    cfg.timeouts = fast();
    let mut ctrl = Controller::new(&regs, cfg).map_err(kind)?;
    sim.run(ctrl.reset(sim)).map_err(kind)?;
    sim.run(ctrl.validate_nvm_checksum(sim)).map_err(kind)?;
    let mac = sim.run(ctrl.read_mac_addr(sim)).map_err(kind)?;
    assert_eq!(
        mac, MAC,
        "a successful read is the real address (gone after {k})"
    );
    let bytes = Igb::ring_bytes(RING);
    let mut tx = TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING).unwrap();
    let mut rx = RxQueue::new(
        sim.alloc(bytes, 4096),
        ctrl.mmio_handle(),
        0,
        RING,
        ctrl.rx_options(),
    )
    .unwrap();
    sim.run(ctrl.configure(sim, &mut tx, &mut rx, RxMode::default()))
        .map_err(kind)?;
    let bufs = rx_buffers(sim, 8);
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(sim);
    ctrl.up(sim);
    let end = sim.now() + s(10);
    let irq = ctrl.irq_handle();
    let ev = loop {
        let (ev, next) = sim.run(ctrl.watchdog(sim)).map_err(kind)?;
        if matches!(ev, LinkEvent::Up { .. }) {
            break ev;
        }
        assert!(sim.now() < end, "link never came up, gone after {k}");
        sim.advance(next.since(sim.now()).min(ms(100)).max(ms(1)));
        ctrl.on_irq(irq.take_irq());
    };
    Ok((ev, regs.accesses()))
}

fn fresh() -> S {
    Sim::new(IgbModel::new(ModelConfig::default()), DMA_BASE)
}

/// Removal after every access of attach, reset, NVM and MAC reads, ring
/// configuration and the watchdog up to link: the driver reports `Gone`,
/// or finishes with exactly the clean run's outcome (the MAC address is
/// checked inside, the link here) when nothing it decides on was read
/// after the removal (a semaphore release or a log line's `CTRL` read at
/// the very end).
#[test]
fn surprise_removal_at_every_access_of_bring_up_is_gone() {
    let (clean, n) = gone_after(&fresh(), u64::MAX).expect("clean bring-up");
    eprintln!("igb bring-up: {n} register accesses");
    let mut finished = 0;
    for k in 0..=n {
        match gone_after(&fresh(), k) {
            Err(Kind::Gone) => {}
            Ok((ev, _)) => {
                assert_eq!(ev, clean, "gone after {k}: a different outcome");
                finished += 1;
            }
            Err(e) => panic!("gone after {k} of {n} accesses: {e:?}"),
        }
    }
    // Only the tail after the last decision may finish.
    assert!(finished <= 12, "{finished} runs finished");
}
