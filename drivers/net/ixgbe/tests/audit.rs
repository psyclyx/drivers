//! `probe`'s auditors over the ixgbe bring-up and data path, and the
//! surprise-removal sweep.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (descriptor publish → `TDT`/`RDT`, a zeroed ring → queue enable) is
//!   ordered by a `Fence::DmaWrite`.
//! * Syncs: every descriptor byte handed to the device is synced for it,
//!   every write-back byte read is synced for the CPU.
//! * Removal: the register block wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up (attach, reset, NVM checksum, address, rings, configure, up,
//!   the watchdog to link), each run under `Sim::run_within`: it ends in
//!   `Kind::Gone`, or `Ok` having lost no read, never a panic or a hang.

mod common;

use core::time::Duration;

use common::*;
use hw::error::Kind;
use ixgbe::ctrl::{Controller, LinkEvent, RxMode};
use ixgbe::regs::IXGBE;
use ixgbe::rx::{Rx, RxQueue};
use ixgbe::tx::TxQueue;
use ixgbe_model::{IxgbeModel, ModelConfig};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{DMA_BASE, DmaBuffer, Sim};

/// Bring-up to a live link, a frame each way, statistics, then down.
fn scenario(cfg: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(cfg);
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
    assert!(rx.post(posted[fr.slot.0 as usize]));
    rx.ring_doorbell(&sim);
    ctrl.update_stats().expect("statistics");
    sim.run(ctrl.down(&sim));
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(IXGBE).span(t, from.saturating_sub(2), to)
    );
}

fn fenced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let c: Counters = Counters::of(&t);
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, IXGBE).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "ixgbe: register writes not ordered after DMA writes"
    );
}

fn synced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let unsynced: Vec<_> = audit::sync(&t, IXGBE).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(
        unsynced,
        [],
        "ixgbe: DMA accesses without cache maintenance"
    );
}

#[test]
fn sfp_82599_is_fenced_and_synced() {
    fenced(ModelConfig::default());
    synced(ModelConfig::default());
}

#[test]
fn x540_is_fenced_and_synced() {
    fenced(ModelConfig::x540());
    synced(ModelConfig::x540());
}

#[test]
fn x550_is_fenced_and_synced() {
    fenced(ModelConfig::x550());
    synced(ModelConfig::x550());
}

/// Every bound a bring-up waits on is far below this; a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(600);

type G<'a> = Controller<&'a Faulty<sim::SimMmio<IxgbeModel>, &'a Removal>>;

/// Attach, reset, validate, address, rings, configure, up and the
/// watchdog to link, with the device gone after `k` register accesses.
/// Returns the outcome, the accesses made and the reads lost.
fn removed_after(cfg: &ModelConfig, k: u64) -> (Result<(), ixgbe::Error>, u64, u64) {
    let sim = Sim::new(IxgbeModel::new(cfg.clone()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let config = config(cfg);
    let r = sim.run_within(HANG, async {
        let mut ctrl: G<'_> = Controller::new(&regs, config)?;
        ctrl.reset(&sim).await?;
        ctrl.validate_nvm_checksum(&sim).await?;
        let mac = ctrl.read_mac_addr(&sim)?;
        assert_eq!(
            mac, MAC,
            "a successful read is the real address (gone after {k})"
        );
        let bytes = G::ring_bytes(RING);
        let mut tx = TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING, 8192)
            .expect("tx ring");
        let mut rx = RxQueue::new(
            sim.alloc(bytes, 4096),
            ctrl.mmio_handle(),
            0,
            RING,
            8192,
            ctrl.rx_options(),
        )
        .expect("rx ring");
        ctrl.configure(&sim, &mut tx, &mut rx, RxMode::default())
            .await?;
        let bufs: Vec<_> = (0..8).map(|_| sim.alloc(BUF, 128)).collect();
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
        rx.ring_doorbell(&sim);
        ctrl.up(&sim).await?;
        let irq = ctrl.irq_handle();
        for _ in 0..100 {
            let (ev, _) = ctrl.watchdog(&sim).await?;
            match ev {
                LinkEvent::Up { .. } => return Ok(()),
                LinkEvent::NoChange => {}
                LinkEvent::Down => panic!("k={k}: link down during bring-up"),
            }
            sim.sleep(hw::time::ms(100)).await;
            ctrl.on_irq(irq.take_irq());
            irq.rearm_other(ctrl.lsc_armed());
        }
        panic!("k={k}: the watchdog never reported the link or the device gone")
    });
    let r =
        r.unwrap_or_else(|| panic!("ixgbe: bring-up with the device gone after {k} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

fn check(cfg: &ModelConfig, k: u64, clean: u64) {
    let (r, _, lost) = removed_after(cfg, k);
    match r {
        Err(e) => assert_eq!(
            e.kind(),
            Kind::Gone,
            "ixgbe: gone after {k} of {clean}: {e:?}"
        ),
        Ok(()) => assert_eq!(
            lost, 0,
            "ixgbe: gone after {k} of {clean}, {lost} reads of all ones, and Ok"
        ),
    }
}

fn clean(cfg: &ModelConfig) -> u64 {
    let (r, n, lost) = removed_after(cfg, u64::MAX);
    r.expect("clean bring-up");
    assert_eq!(lost, 0);
    n
}

#[test]
fn surprise_removal_at_every_access_of_x540_bring_up_is_gone() {
    let cfg = ModelConfig::x540();
    let n = clean(&cfg);
    eprintln!("x540 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}

#[test]
fn surprise_removal_at_every_access_of_82599_sfp_bring_up_is_gone() {
    let cfg = ModelConfig::default();
    let n = clean(&cfg);
    eprintln!("82599 SFP bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}

#[test]
fn surprise_removal_at_every_access_of_x550_bring_up_is_gone() {
    let cfg = ModelConfig::x550();
    let n = clean(&cfg);
    eprintln!("x550 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}
