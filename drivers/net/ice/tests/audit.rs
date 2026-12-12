//! `probe`'s auditors over the ice bring-up and data path, and the
//! surprise-removal sweep.
//!
//! * Fences: every register write that follows a CPU write to DMA memory
//!   (an admin command or a posted event buffer → `ATQT`/`ARQT`; a zeroed
//!   control or data ring → its base/enable registers; descriptors →
//!   `QTX_COMM_DBELL`/`QRX_TAIL`) is ordered by a `Fence::DmaWrite`.
//! * Syncs: every byte handed to the device is synced for it, every byte
//!   read back (completions, responses, events, write-backs) synced for
//!   the CPU.
//! * Removal: the register block wrapped in `probe::Faulty` with
//!   `Removal::after(k)` for every `k` up to the access count of a clean
//!   bring-up (reset, discovery, package with the VLAN mode, VSI with
//!   RSS, a queue pair, interrupts, link events, PHY configuration to
//!   link up), each under `Sim::run_within`: it ends in
//!   `Kind::Gone`, or `Ok` having lost no read, never a panic or a hang.

mod common;

use core::time::Duration;

use common::*;
use hw::error::Kind;
use hw::time::ms;
use ice::cq::ControlQueue;
use ice::ctrl::{Controller, LinkEvent};
use ice::regs::{ADMINQ, ICE};
use ice::rx::{Rx, RxOptions, RxQueue};
use ice::tx::{TxFlags, TxQueue};
use ice_model::{IceModel, ModelConfig, pkg};
use probe::fault::{Faulty, Removal};
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{DMA_BASE, DmaBuffer, Sim};

/// Bring-up to a live link, a frame each way, an event, then teardown.
fn scenario(cfg: ModelConfig) -> Vec<Stamped> {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(cfg);
    let f = test_frame(300);
    let (_buf, h) = transmit(&sim, &mut tx, &f, TxFlags::default());
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted())
            .map(|t| t.bytes)
            .as_deref(),
        Some(&f[..])
    );
    assert!(tx.reclaim(&sim, &h));
    let g = test_frame(200);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &g) else {
        panic!("no frame");
    };
    assert_eq!(frame_bytes(&bufs, &fr), g);
    assert!(rx.post(bufs[fr.slot.0 as usize].bus_addr()));
    rx.ring_doorbell(&sim);
    sim.with_device(|m, cx| m.set_partner(cx, false));
    assert_eq!(ctrl.service(&sim).unwrap().link, LinkEvent::Down);
    sim.run(ctrl.stop_tx_queue(&sim, &mut tx)).unwrap();
    sim.run(ctrl.disable_rx_queue(&sim, 0)).unwrap();
    sim.run(ctrl.shutdown(&sim));
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(ICE).span(t, from.saturating_sub(2), to));
}

fn fenced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let c: Counters = Counters::of(&t);
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, ICE).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "ice: register writes not ordered after DMA writes"
    );
}

fn synced(cfg: ModelConfig) {
    let t = scenario(cfg);
    let unsynced: Vec<_> = audit::sync(&t, ICE).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "ice: DMA accesses without cache maintenance");
}

#[test]
fn e810_is_fenced_and_synced() {
    fenced(ModelConfig::default());
    synced(ModelConfig::default());
}

#[test]
fn e830_is_fenced_and_synced() {
    fenced(ModelConfig::e830());
    synced(ModelConfig::e830());
}

/// Every bound a bring-up waits on is far below this; a run that outlives
/// it is a hang.
const HANG: Duration = Duration::from_secs(600);

type R<'a> = &'a Faulty<sim::SimMmio<IceModel>, &'a Removal>;

/// Reset, discovery, package, VSI, a queue pair, interrupts and link
/// events, with the device gone after `k` register accesses. Returns the
/// outcome, the accesses made and the reads lost.
fn removed_after(cfg: &ModelConfig, k: u64) -> (Result<(), ice::Error>, u64, u64) {
    let sim = Sim::new(IceModel::new(cfg.clone()), DMA_BASE);
    let removal = Removal::after(k);
    let regs = Faulty::new(sim.mmio(), &removal);
    let config = config(cfg);
    let blob = pkg::default_package();
    let r = sim.run_within(HANG, async {
        let aq = ControlQueue::new(
            ADMINQ,
            sim.alloc(GEO.sq_bytes(), 4096),
            sim.alloc(GEO.rq_bytes(), 4096),
            GEO,
        )?;
        let mut ctrl: Controller<R<'_>, _> = Controller::new(&regs, aq, config)?;
        ctrl.reset(&sim).await?;
        ctrl.discover(&sim).await?;
        ctrl.load_package(&sim, &blob).await?;
        ctrl.add_vsi(&sim, 0, 1).await?;
        let mut tx = TxQueue::new(sim.alloc(64 * 16, 4096), ctrl.mmio_handle(), 0, 64, 8160)?;
        ctrl.start_tx_queue(&sim, &mut tx).await?;
        let mut rx = RxQueue::new(
            sim.alloc(64 * 32, 4096),
            ctrl.mmio_handle(),
            0,
            64,
            8160,
            RxOptions::default(),
        )?;
        ctrl.configure_rx_queue(&sim, &rx)?;
        let bufs: Vec<_> = (0..16).map(|_| sim.alloc(BUF, 128)).collect();
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
        rx.ring_doorbell(&sim);
        ctrl.enable_rx_queue(&sim, 0).await?;
        ctrl.map_queue_irq(0, 0, 1)?;
        ctrl.enable_misc_irq(0)?;
        let status = ctrl.enable_link_events(&sim).await?;
        ctrl.configure_link(&sim, true).await?;
        if status.up() {
            return Ok(());
        }
        for _ in 0..100 {
            if let LinkEvent::Up { .. } = ctrl.service(&sim)?.link {
                return Ok(());
            }
            sim.sleep(ms(10)).await;
        }
        panic!("k={k}: link never came up nor the device left")
    });
    let r =
        r.unwrap_or_else(|| panic!("ice: bring-up with the device gone after {k} accesses hung"));
    (r, removal.accesses(), removal.lost_reads())
}

fn check(cfg: &ModelConfig, k: u64, clean: u64) {
    let (r, _, lost) = removed_after(cfg, k);
    match r {
        Err(e) => assert_eq!(
            e.kind(),
            Kind::Gone,
            "ice: gone after {k} of {clean}: {e:?}"
        ),
        Ok(()) => assert_eq!(
            lost, 0,
            "ice: gone after {k} of {clean}, {lost} reads of all ones, and Ok"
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
fn surprise_removal_at_every_access_of_e810_bring_up_is_gone() {
    let cfg = ModelConfig::default();
    let n = clean(&cfg);
    eprintln!("e810 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}

#[test]
fn surprise_removal_at_every_access_of_e823_bring_up_is_gone() {
    let cfg = ModelConfig::e823();
    let n = clean(&cfg);
    eprintln!("e823 bring-up: {n} register accesses");
    for k in 0..n {
        check(&cfg, k, n);
    }
}
