//! `probe::audit::sync` over CDC NCM on the model host (which fences and
//! rings a doorbell for every transfer it is handed, as an HCD does):
//! binding (NTB parameters, the control requests), aggregated NTBs sent
//! and parsed back in loopback, and link notifications. Every NTB byte
//! the aggregator writes is synced for the device before it is sent, and
//! every byte the parser and the notification decoder read is synced for
//! the CPU.

mod common;

use common::*;
use probe::{audit, decode};
use usb::wire::ch9::Speed;
use usb_model::ncm::NcmModelConfig;

fn scenario(speed: Speed) {
    let mut n = net_with(NcmModelConfig::default(), speed, |_| {});
    n.model(|m| m.loopback = true);
    let frames: Vec<_> = (0..12).map(|i| frame(60 + i * 97, i as u8)).collect();
    n.send(&frames);
    assert_eq!(n.recv_all(), frames);
    let _ = n.notifications();
    let t = n.w.sim.records();
    // The trace has what the auditor needs: fences, syncs both ways.
    let c: probe::metrics::Counters = probe::metrics::Counters::of(&t);
    assert!(
        c.fences > 0 && c.syncs_for_device > 0 && c.syncs_for_cpu > 0,
        "{c}"
    );
    assert_eq!(audit::fences(&t, &[]).count(), 0);
    let unsynced: Vec<_> = audit::sync(&t, &[]).collect();
    for x in &unsynced {
        let (from, to) = match *x {
            audit::Unsynced::Write { write, fence, .. } => (write, fence),
            audit::Unsynced::Read { read, .. } => (read.saturating_sub(6), read),
        };
        eprintln!("{x}\n{}", decode::with(&[]).span(&t, from, to));
    }
    assert_eq!(
        unsynced,
        [],
        "usb-ncm: DMA accesses without cache maintenance"
    );
}

#[test]
fn high_speed_bind_tx_rx_and_notifications_are_synced() {
    scenario(Speed::High);
}

#[test]
fn super_speed_bind_tx_rx_and_notifications_are_synced() {
    scenario(Speed::Super);
}
