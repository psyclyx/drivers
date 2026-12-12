//! `probe`'s auditors over the e1000e bring-up and data path: every
//! register write that follows a CPU write to DMA memory is fenced, and
//! every descriptor byte the driver hands over or reads back is synced.
//! The sim records register accesses, fences and DMA reads, writes and
//! syncs as `probe` records.

mod common;

use common::*;
use e1000e::regs::E1000E;
use e1000e::rx::Rx;
use e1000e_model::ModelConfig;
use probe::{Stamped, audit, decode, metrics::Counters};
use sim::{BusAddr, DmaBuffer};

/// Bring-up to a live link, one frame out and reclaimed, one frame in and
/// its buffer re-posted, the way a network stack drives the rings.
fn scenario() -> Vec<Stamped> {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize - 1);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let ev = wait_link(&sim, &mut ctrl).expect("watchdog");
    assert!(matches!(ev, e1000e::ctrl::LinkEvent::Up { .. }), "{ev:?}");
    sim.run(ctrl.update_stats(&sim)).expect("statistics");

    let f = test_frame(300);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert!(sim.with_device(|m, _| m.take_transmitted()).is_some());
    assert!(tx.reclaim(&sim, &h).is_some());

    let posted: Vec<BusAddr> = bufs.iter().map(DmaBuffer::bus_addr).collect();
    let Some(Rx::Frame(got)) = inject(&sim, &mut rx, &test_frame(128)) else {
        panic!("no frame");
    };
    assert_eq!(frame_bytes(&bufs, &posted, &got), test_frame(128));
    assert!(rx.post(posted[got.slot.0 as usize]));
    rx.ring_doorbell(&sim).expect("rdt");
    let _ = take_irq(&mut ctrl);

    // The restart path (linux: e1000e_down, e1000e_reset, e1000e_up):
    // `configure` re-zeroes both rings before handing them back.
    sim.run(ctrl.down(&sim));
    sim.run(ctrl.reset(&sim)).expect("reset");
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert!(matches!(
        wait_link(&sim, &mut ctrl).expect("watchdog"),
        e1000e::ctrl::LinkEvent::Up { .. }
    ));
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert!(tx.reclaim(&sim, &h).is_some());
    sim.records()
}

fn show(t: &[Stamped], what: &dyn core::fmt::Display, from: usize, to: usize) {
    eprintln!("{what}");
    eprint!(
        "{}",
        decode::with(E1000E).span(t, from.saturating_sub(2), to)
    );
}

#[test]
fn bring_up_and_data_path_are_fenced() {
    let t = scenario();
    let c: Counters = Counters::of(&t);
    assert!(c.fences > 0 && c.dma_writes > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0);
    let unfenced: Vec<_> = audit::fences(&t, E1000E).collect();
    for u in &unfenced {
        show(&t, u, u.dma, u.write);
    }
    assert_eq!(
        unfenced,
        [],
        "e1000e: register writes not ordered after DMA writes"
    );
}

#[test]
fn bring_up_and_data_path_are_synced() {
    let t = scenario();
    let unsynced: Vec<_> = audit::sync(&t, E1000E).collect();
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
        "e1000e: DMA accesses without cache maintenance"
    );
}
