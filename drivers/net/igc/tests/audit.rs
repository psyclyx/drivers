//! `probe`'s auditors over the igc bring-up and data path, and a
//! surprise-removal sweep over attach and bring-up.
//!
//! The sim records every register access, fence, DMA access and sync as
//! `probe` records; `audit::fences` checks that every register write after
//! a CPU write to descriptor memory is ordered behind a `Fence::DmaWrite`
//! (Linux `writel()`'s implied `wmb()`), `audit::sync` that every byte
//! handed to or read back from the device is covered by `sync_for_*`.

mod common;

use common::*;
use hw::error::Kind;
use igc::Error;
use igc::ctrl::{Controller, LinkEvent};
use igc::regs::IGC;
use igc::rx::Rx;
use igc::rx::RxQueue;
use igc::tx::TxQueue;
use igc_model::{IgcModel, ModelConfig};
use probe::fault::{Faulty, GoneAfter};
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{DmaBuffer, Sim, SimMmio};

/// Bring-up to a live link, one frame each way with its completion
/// reclaimed and its buffer re-posted, statistics, then `down`. Payload
/// buffers are synced the way a network stack would.
fn scenario() -> Vec<Stamped> {
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());

    let out = test_frame(128);
    let (_buf, h) = transmit(&sim, &mut tx, &out);
    sim.tick();
    assert!(tx.reclaim(&sim, &h), "transmit completes");

    let inbound = test_frame(200);
    let posted = posted_addrs(&bufs);
    let Some(Rx::Frame(f)) = inject(&sim, &mut rx, &inbound) else {
        panic!("frame not received");
    };
    let buf = bufs
        .iter()
        .find(|b| b.bus_addr() == posted[f.slot.0 as usize])
        .expect("slot maps to a buffer");
    buf.sync_for_cpu(usize::from(f.data_offset), usize::from(f.len));
    assert_eq!(
        frame_bytes(&bufs, &posted, &f),
        inbound[..usize::from(f.len)]
    );
    assert!(rx.post(buf.bus_addr()));
    rx.ring_doorbell(&sim);

    ctrl.update_stats().expect("statistics");
    sim.run(ctrl.down(&sim));
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!("{}", decode::with(IGC).span(t, from.saturating_sub(2), to));
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    let t = scenario();
    let c: Counters = Counters::of(&t);
    eprint!("{c}");
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, IGC).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "igc: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_and_data_path_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, IGC).collect();
    for u in &unsynced {
        let (from, to) = match *u {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read, read),
        };
        show(&t, u, from, to);
    }
    assert_eq!(unsynced, [], "igc: DMA accesses without cache maintenance");
}

type Gone<'a> = &'a Faulty<SimMmio<IgcModel>, GoneAfter>;

/// Attach and bring up to a live link over a register block that leaves
/// the bus after `k` accesses. `Ok(n)` with the access count when the
/// whole bring-up finished before the device left.
fn bring_up_gone_after(k: u64) -> Result<u64, Error> {
    let cfg = ModelConfig::default();
    let config = config(&cfg);
    let sim = Sim::new(IgcModel::new(cfg), sim::DMA_BASE);
    let regs = Faulty::new(sim.mmio(), GoneAfter { accesses: k });
    let run = || -> Result<(), Error> {
        let mut ctrl: Controller<Gone<'_>> = Controller::new(&regs, config)?;
        let mac = sim.run(ctrl.identify(&sim, None))?;
        assert_eq!(mac, MAC, "identify returned a garbage MAC");
        let bytes = Controller::<Gone<'_>>::ring_bytes(RING);
        let mut tx =
            TxQueue::new(sim.alloc(bytes, 4096), ctrl.mmio_handle(), 0, RING).expect("tx ring");
        let mut rx = RxQueue::new(
            sim.alloc(bytes, 4096),
            ctrl.mmio_handle(),
            0,
            RING,
            ctrl.rx_options(),
        )
        .expect("rx ring");
        sim.run(ctrl.power_up_link(&sim))?;
        sim.run(ctrl.configure(&sim, &mut tx, &mut rx, igc::ctrl::RxMode::default()))?;
        let bufs = rx_buffers(&sim, 8);
        rx.refill(bufs.iter().map(DmaBuffer::bus_addr));
        rx.ring_doorbell(&sim);
        ctrl.up(&sim);
        let irq = ctrl.irq_handle();
        for _ in 0..100 {
            let w = sim.run(ctrl.watchdog(&sim))?;
            match w.event {
                LinkEvent::Up { .. } => return Ok(()),
                LinkEvent::NoChange => {}
                LinkEvent::Down => panic!("k={k}: link down during bring-up"),
            }
            sim.advance(ms(100));
            ctrl.on_irq(irq.take_irq());
            irq.rearm_queue(1);
        }
        panic!("k={k}: the watchdog never reported the link or the device gone")
    };
    run().map(|()| regs.accesses())
}

/// The whole bring-up's access count: past it, nothing fails.
fn total_accesses() -> u64 {
    static TOTAL: std::sync::OnceLock<u64> = std::sync::OnceLock::new();
    *TOTAL.get_or_init(|| bring_up_gone_after(u64::MAX).expect("bring-up without faults"))
}

fn check(k: u64, total: u64) {
    match bring_up_gone_after(k) {
        Ok(n) => assert!(k >= total, "k={k}: Ok after {n} of {total} accesses"),
        Err(e) => assert_eq!(e.kind(), Kind::Gone, "k={k}: {e:?}"),
    }
}

#[test]
fn surprise_removal_anywhere_in_bring_up_is_gone() {
    let total = total_accesses();
    eprintln!("bring-up: {total} register accesses");
    // Every k: attach, identify, configure, up and the watchdog runs
    // (about a second of test time).
    for k in 0..=total {
        check(k, total);
    }
}
