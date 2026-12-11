//! `probe`'s auditors over the igb bring-up and data path, and a
//! surprise-removal sweep over attach, bring-up and everything after it.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (descriptor publish → `TDT`/`RDT`) is ordered by a `Fence::DmaWrite`.
//! * Syncs: every descriptor byte handed to the device is synced for it,
//!   and every write-back byte read (`DD`, length) is synced for the CPU.
//! * Gone: with the register block vanishing after any number of accesses,
//!   attach, bring-up, the data path, a statistics update, down, reset and
//!   a second bring-up end in an error of kind `Gone`, never a panic, a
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

type F = Faulty<Mm, GoneAfter>;
type G<'a> = Controller<&'a F>;

/// How far a run over a vanishing register block got.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Reached {
    /// Link up after bring-up; the run stopped there.
    Link(LinkEvent),
    /// Link up again after the data path, a statistics update, down,
    /// reset and reconfigure; `gptc` is the transmit count the statistics
    /// read.
    Again(LinkEvent, u64),
}

/// Attach, bring up and configure over a register block that is gone after
/// `k` accesses, on `sim`, and with `tail` go on past link up (see
/// [`after_link`]). `Ok((reached, n))`: how far the run got and the
/// accesses it made; `Err(kind)`: how the driver reported the removal.
fn gone_after(sim: &S, k: u64, tail: bool) -> Result<(Reached, u64), Kind> {
    let regs: F = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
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
    let bufs = rx_buffers(sim, 8);
    start(sim, &mut ctrl, &mut tx, &mut rx, &bufs).map_err(kind)?;
    let ev = until_link(sim, &mut ctrl, k).map_err(kind)?;
    let reached = if tail {
        after_link(sim, &mut ctrl, &mut tx, &mut rx, &bufs, k).map_err(kind)?
    } else {
        Reached::Link(ev)
    };
    Ok((reached, regs.accesses()))
}

/// `igb_configure()` .. `igb_up()`: rings programmed, buffers posted,
/// `RDT` rung, interrupts on.
fn start<'a>(
    sim: &S,
    ctrl: &mut G<'a>,
    tx: &mut TxQueue<&'a F, Dma>,
    rx: &mut RxQueue<&'a F, Dma>,
    bufs: &[Dma],
) -> Result<(), igb::Error> {
    sim.run(ctrl.configure(sim, tx, rx, RxMode::default()))?;
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    rx.ring_doorbell(sim);
    ctrl.up(sim);
    Ok(())
}

/// The watchdog on its deadlines until it reports the link up.
fn until_link(sim: &S, ctrl: &mut G<'_>, k: u64) -> Result<LinkEvent, igb::Error> {
    let end = sim.now() + s(10);
    let irq = ctrl.irq_handle();
    loop {
        let (ev, next) = sim.run(ctrl.watchdog(sim))?;
        if matches!(ev, LinkEvent::Up { .. }) {
            return Ok(ev);
        }
        assert!(sim.now() < end, "link never came up, gone after {k}");
        sim.advance(next.since(sim.now()).min(ms(100)).max(ms(1)));
        ctrl.on_irq(irq.take_irq());
    }
}

/// Past link up: a frame transmitted and reclaimed, a frame received and
/// its buffer reposted, the interrupt taken, the counters updated, then
/// `igb_down()`, `igb_reset()`, configure, up and the watchdog to link
/// again. The data path has no error to return (a lost `TDT` write is a
/// frame that never completes, an all-ones `ICR` decodes as `DRSTA`, a
/// reset request); the control steps around it report the removal.
fn after_link<'a>(
    sim: &S,
    ctrl: &mut G<'a>,
    tx: &mut TxQueue<&'a F, Dma>,
    rx: &mut RxQueue<&'a F, Dma>,
    bufs: &[Dma],
    k: u64,
) -> Result<Reached, igb::Error> {
    let f = test_frame(300);
    let mut buf = sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    buf.sync_for_device(0, f.len());
    let seg = igb::tx::Segment::new(buf.bus_addr(), f.len() as u32);
    let h = tx
        .transmit(sim, core::iter::once(seg), igb::tx::TxFlags::default())
        .expect("ring has room");
    if sim.with_device(|m, _| m.take_transmitted()).is_some() {
        assert!(
            tx.reclaim(sim, &h),
            "a sent frame completes (gone after {k})"
        );
    }
    let g = test_frame(200);
    if sim.with_device(|m, bus| m.inject_frame(bus, &g)) {
        sim.tick();
        if let Some(Rx::Frame(fr)) = rx.receive(sim) {
            assert!(rx.post(bufs[fr.slot.0 as usize % bufs.len()].bus_addr()));
            rx.ring_doorbell(sim);
        }
    }
    let irq = ctrl.irq_handle();
    let ev = irq.take_irq();
    ctrl.on_irq(ev);
    ctrl.update_stats()?;
    let gptc = ctrl.stats().gptc;
    sim.run(ctrl.watchdog(sim))?;
    sim.run(ctrl.down(sim));
    sim.run(ctrl.reset(sim))?;
    tx.reset();
    rx.reset();
    start(sim, ctrl, tx, rx, bufs)?;
    let ev = until_link(sim, ctrl, k)?;
    Ok(Reached::Again(ev, gptc))
}

fn fresh() -> S {
    Sim::new(IgbModel::new(ModelConfig::default()), DMA_BASE)
}

/// Sweep removal over `from..=n` (`n`: the clean run's accesses): the
/// driver reports `Gone`, or finishes with exactly the clean run's
/// outcome when nothing it decides on was read after the removal (a
/// semaphore release or a log line's `CTRL` read at the very end).
/// Returns how many runs finished.
fn sweep(from: impl Fn(u64) -> u64, tail: bool) -> (u64, u64) {
    let (clean, n) = gone_after(&fresh(), u64::MAX, tail).expect("clean run");
    let mut finished = 0;
    for k in from(n)..=n {
        match gone_after(&fresh(), k, tail) {
            Err(Kind::Gone) => {}
            Ok((r, _)) => {
                assert_eq!(r, clean, "gone after {k}: a different outcome");
                finished += 1;
            }
            Err(e) => panic!("gone after {k} of {n} accesses: {e:?}"),
        }
    }
    (finished, n)
}

/// Removal after every access of attach, reset, NVM and MAC reads, ring
/// configuration and the watchdog up to link.
#[test]
fn surprise_removal_at_every_access_of_bring_up_is_gone() {
    let (finished, n) = sweep(|_| 0, false);
    eprintln!("igb bring-up: {n} register accesses");
    // Only the tail after the last decision may finish.
    assert!(finished <= 12, "{finished} runs finished");
}

/// Removal after every access past link up: the data path, the interrupt,
/// the statistics update, the watchdog, down, reset and the second
/// bring-up.
#[test]
fn surprise_removal_after_link_up_is_gone() {
    let (_, link) = gone_after(&fresh(), u64::MAX, false).expect("clean bring-up");
    let (finished, n) = sweep(|_| link, true);
    eprintln!("igb past link up: {} register accesses", n - link);
    assert!(finished <= 12, "{finished} runs finished");
}
