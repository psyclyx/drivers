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
use probe::fault::{Faulty, Removal};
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

type F<'r> = Faulty<Mm, &'r Removal>;
type G<'a> = Controller<&'a F<'a>>;

/// Every bound a step can wait on is far below this; a step that outlives
/// it is a hang.
const HANG: core::time::Duration = s(600);

/// One control step under [`HANG`].
fn step<T>(sim: &S, k: u64, f: impl core::future::Future<Output = T>) -> T {
    sim.run_within(HANG, f)
        .unwrap_or_else(|| panic!("igb: a step with the device gone after {k} accesses hung"))
}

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

/// One run over a register block that leaves the bus after `k` accesses.
struct Run {
    /// How far it got (`Ok`), or how the driver reported the removal.
    result: Result<Reached, Kind>,
    /// Register accesses made (the clean run's count bounds the sweep).
    accesses: u64,
    /// Reads answered with all ones because the device was gone.
    lost: u64,
}

/// Attach, bring up and configure over a register block that is gone after
/// `k` accesses (one `Removal`), on `sim`, each control step under
/// `Sim::run_within`, and with `tail` go on past link up (see
/// [`after_link`]).
fn gone_after(sim: &S, k: u64, tail: bool) -> Run {
    let plan = Removal::after(k);
    let result = run(sim, &plan, k, tail);
    Run {
        result,
        accesses: plan.accesses(),
        lost: plan.lost_reads(),
    }
}

fn run(sim: &S, plan: &Removal, k: u64, tail: bool) -> Result<Reached, Kind> {
    let regs: F = Faulty::new(sim.mmio(), plan);
    let kind = |e: igb::Error| e.kind();
    // Short bounds: every wait polls an all-ones register at worst.
    let mut cfg = config();
    cfg.timeouts = fast();
    let mut ctrl = Controller::new(&regs, cfg).map_err(kind)?;
    step(sim, k, ctrl.reset(sim)).map_err(kind)?;
    step(sim, k, ctrl.validate_nvm_checksum(sim)).map_err(kind)?;
    let mac = step(sim, k, ctrl.read_mac_addr(sim)).map_err(kind)?;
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
    start(sim, k, &mut ctrl, &mut tx, &mut rx, &bufs).map_err(kind)?;
    let ev = until_link(sim, &mut ctrl, k).map_err(kind)?;
    if tail {
        after_link(sim, &mut ctrl, &mut tx, &mut rx, &bufs, k).map_err(kind)
    } else {
        Ok(Reached::Link(ev))
    }
}

/// `igb_configure()` .. `igb_up()`: rings programmed, buffers posted,
/// `RDT` rung, interrupts on.
fn start<'a>(
    sim: &S,
    k: u64,
    ctrl: &mut G<'a>,
    tx: &mut TxQueue<&'a F<'a>, Dma>,
    rx: &mut RxQueue<&'a F<'a>, Dma>,
    bufs: &[Dma],
) -> Result<(), igb::Error> {
    step(sim, k, ctrl.configure(sim, tx, rx, RxMode::default()))?;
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
        let (ev, next) = step(sim, k, ctrl.watchdog(sim))?;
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
    tx: &mut TxQueue<&'a F<'a>, Dma>,
    rx: &mut RxQueue<&'a F<'a>, Dma>,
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
    step(sim, k, ctrl.watchdog(sim))?;
    step(sim, k, ctrl.down(sim));
    step(sim, k, ctrl.reset(sim))?;
    tx.reset();
    rx.reset();
    start(sim, k, ctrl, tx, rx, bufs)?;
    let ev = until_link(sim, ctrl, k)?;
    Ok(Reached::Again(ev, gptc))
}

fn fresh() -> S {
    Sim::new(IgbModel::new(ModelConfig::default()), DMA_BASE)
}

/// Sweep removal over `from..=n` (`n`: the clean run's accesses): every
/// run ends `Gone`, or `Ok` with exactly the clean run's outcome having
/// read nothing from the departed device (only trailing writes lost).
/// Returns how many runs finished.
fn sweep(from: impl Fn(u64) -> u64, tail: bool) -> (u64, u64) {
    let clean = gone_after(&fresh(), u64::MAX, tail);
    let (want, n) = (clean.result.expect("clean run"), clean.accesses);
    assert_eq!(clean.lost, 0);
    let mut finished = 0;
    for k in from(n)..=n {
        let r = gone_after(&fresh(), k, tail);
        match r.result {
            Err(Kind::Gone) => {}
            Ok(got) => {
                assert_eq!(got, want, "gone after {k}: a different outcome");
                assert_eq!(
                    r.lost, 0,
                    "igb: gone after {k} of {n} accesses, {} reads of all ones, and Ok",
                    r.lost
                );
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
    eprintln!("igb bring-up: {n} register accesses, {finished} runs lost only writes");
}

/// Removal after every access past link up: the data path, the interrupt,
/// the statistics update, the watchdog, down, reset and the second
/// bring-up.
#[test]
fn surprise_removal_after_link_up_is_gone() {
    let link = gone_after(&fresh(), u64::MAX, false).accesses;
    let (finished, n) = sweep(|_| link, true);
    eprintln!(
        "igb past link up: {} register accesses, {finished} runs lost only writes",
        n - link
    );
}

/// The device leaves the bus at the `nth` read (counting from 1) of
/// `offset`: that read and everything after it see all ones.
struct GoneAtRead {
    offset: usize,
    nth: core::cell::Cell<u32>,
    gone: core::cell::Cell<bool>,
}

impl probe::fault::Plan for GoneAtRead {
    fn read(
        &self,
        _: u64,
        offset: usize,
        width: hw::regmap::Width,
        device: impl FnOnce() -> u64,
    ) -> u64 {
        if offset == self.offset {
            self.nth.set(self.nth.get().saturating_sub(1));
            if self.nth.get() == 0 {
                self.gone.set(true);
            }
        }
        if self.gone.get() {
            probe::record::width_mask(width)
        } else {
            device()
        }
    }
    fn write(&self, _: u64, _: usize, _: hw::regmap::Width, value: u64) -> Option<u64> {
        (!self.gone.get()).then_some(value)
    }
}

/// Regression (removal sweep, wave 6): the watchdog's link-up step read
/// `CTRL` for its "Flow Control" message after the link and PHY checks;
/// a device gone by then answered all ones, which decoded as RX/TX flow
/// control, and the step reported `LinkEvent::Up`. An all-ones `CTRL`
/// (bit 1 is reserved) is now `Gone`.
#[test]
fn link_up_with_ctrl_reading_all_ones_is_gone() {
    // How many CTRL reads a clean bring-up to link makes: the last is the
    // watchdog's, for the message.
    let sim = fresh();
    gone_after(&sim, u64::MAX, false).result.expect("clean");
    let ctrl = igb::regs::CTRL.offset;
    let n = probe::query::reads(&sim.records(), ctrl).count() as u32;
    let sim = fresh();
    let plan = GoneAtRead {
        offset: ctrl,
        nth: core::cell::Cell::new(n),
        gone: core::cell::Cell::new(false),
    };
    let regs = Faulty::new(sim.mmio(), &plan);
    let mut cfg = config();
    cfg.timeouts = fast();
    let mut ctrl = Controller::new(&regs, cfg).unwrap();
    step(&sim, 0, ctrl.reset(&sim)).unwrap();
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
    step(
        &sim,
        0,
        ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default()),
    )
    .unwrap();
    ctrl.up(&sim);
    let r = loop {
        match step(&sim, 0, ctrl.watchdog(&sim)) {
            Ok((LinkEvent::NoChange, next)) => sim.advance(next.since(sim.now()).max(ms(1))),
            r => break r,
        }
    };
    assert!(plan.gone.get(), "the watchdog read CTRL");
    assert_eq!(r.map(|(ev, _)| ev), Err(igb::Error::Gone));
}
