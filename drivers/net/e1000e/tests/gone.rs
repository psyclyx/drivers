//! Surprise removal at every register access of bring-up: the register
//! block is wrapped in `probe::Faulty` with `GoneAfter { accesses: k }`,
//! so from access `k` on every read is all ones and every write is lost.
//! For every `k` short of a full bring-up the driver must return an error
//! whose kind is `Gone`: no panic, no hang, no `Ok` built from all-ones.

mod common;

use common::*;
use e1000e::ctrl::{Controller, LinkEvent, RxMode};
use e1000e::rx::RxQueue;
use e1000e::tx::TxQueue;
use e1000e::{Error, State};
use e1000e_model::{E1000eModel, ModelConfig};
use hw::error::Kind;
use probe::fault::{Faulty, GoneAfter};
use sim::{DmaBuffer, Sim};

type F = Faulty<Mm, GoneAfter>;

/// Where a run stopped (printed with `Debug` when the sweep fails).
#[derive(Debug)]
#[allow(dead_code)] // the step names and access counts are read through `Debug`
enum Outcome {
    /// Every step succeeded and the link came up.
    Up,
    /// A step that ran into the removal returned `Ok` (it started at
    /// access `.1`).
    Garbage(&'static str, u64),
    /// A step failed.
    Failed(&'static str, Error),
    /// The watchdog never reported a link (the device looked alive but
    /// silent: all-ones taken for data).
    NoLink,
}

/// Attach, reset, NVM checks, MAC address, rings, configure, up and the
/// watchdog until link, then one statistics update, with the device gone
/// after `k` accesses.
/// Returns the outcome and how many accesses the run made.
fn bring_up_gone_after(k: u64) -> (Outcome, u64) {
    let sim = Sim::new(E1000eModel::new(ModelConfig::default()), sim::DMA_BASE);
    let regs: F = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let outcome = run(&sim, &regs);
    (outcome, regs.accesses())
}

fn run(sim: &S, regs: &F) -> Outcome {
    let mut cfg = config();
    cfg.timeouts = fast();
    let k = regs.plan().accesses;
    // A step that ran into the removal (its accesses crossed `k`) must not
    // succeed: whatever it read after that was all ones.
    macro_rules! step {
        ($what:literal, $e:expr) => {{
            let before = regs.accesses();
            match $e {
                Ok(_) if before < k && regs.accesses() > k => {
                    return Outcome::Garbage($what, before);
                }
                Ok(v) => v,
                Err(e) => return Outcome::Failed($what, e),
            }
        }};
    }
    let mut ctrl = step!("attach", Controller::new(regs, None, cfg));
    step!("reset", sim.run(ctrl.reset(sim)));
    step!("checksum", sim.run(ctrl.validate_nvm_checksum(sim)));
    step!("mac", sim.run(ctrl.read_mac_addr(sim)));
    let bytes = Controller::<&F>::ring_bytes(RING);
    let mut tx = step!(
        "tx ring",
        TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING)
    );
    let mut rx = step!(
        "rx ring",
        RxQueue::new(
            sim.alloc(bytes, 4096),
            ctrl.mmio_handle(),
            0,
            RING,
            ctrl.rx_options()
        )
    );
    step!(
        "configure",
        sim.run(ctrl.configure(sim, &mut tx, &mut rx, RxMode::default()))
    );
    let bufs = rx_buffers(sim, 8);
    rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
    step!("rdt", rx.ring_doorbell(sim));
    ctrl.up(sim);
    for _ in 0..60 {
        let (ev, _) = step!("watchdog", sim.run(ctrl.watchdog(sim, sim.now())));
        if matches!(ev, LinkEvent::Up { .. }) {
            // The watchdog's statistics update (linux: e1000_watchdog_task()).
            step!("stats", sim.run(ctrl.update_stats(sim)));
            return Outcome::Up;
        }
        sim.advance(ms(100));
    }
    Outcome::NoLink
}

#[test]
fn surprise_removal_at_every_access_of_bring_up_is_reported_as_gone() {
    let (full, total) = bring_up_gone_after(u64::MAX);
    assert!(matches!(full, Outcome::Up), "{full:?}");
    let mut wrong = Vec::new();
    for k in 0..total {
        let (o, _) = bring_up_gone_after(k);
        match &o {
            Outcome::Failed(_, e) if e.kind() == Kind::Gone => {}
            _ => wrong.push((k, o)),
        }
    }
    for (k, o) in &wrong {
        eprintln!("gone after {k}: {o:?}");
    }
    assert!(
        wrong.is_empty(),
        "{} of {total} removal points not reported as Gone",
        wrong.len()
    );
}

#[test]
fn a_controller_that_saw_the_device_go_is_failed() {
    let (o, _) = bring_up_gone_after(40);
    assert!(matches!(o, Outcome::Failed(_, Error::Gone)), "{o:?}");
    let sim = Sim::new(E1000eModel::new(ModelConfig::default()), sim::DMA_BASE);
    let regs: F = Faulty::new(sim.mmio(), GoneAfter { accesses: 40 });
    let mut cfg = config();
    cfg.timeouts = fast();
    let mut ctrl = Controller::new(&regs, None, cfg).expect("attach");
    assert!(sim.run(ctrl.reset(&sim)).is_err());
    assert_eq!(ctrl.state(), State::Failed);
}
