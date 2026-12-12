//! `e1000e_update_stats()` against the model: the 82574L's plan (MAC
//! collision counters in half duplex, no `TNCRS`), the deltas the
//! watchdog feeds to adaptive IFS and the simple ITR, the link and `Gone`
//! guards.

mod common;

use common::*;
use e1000e::regs::stats as r;
use e1000e::stats::{Deltas, HwStats};
use e1000e_model::ModelConfig;

/// Traffic both ways: `n` frames received and `n` transmitted.
fn traffic(sim: &S, tx: &mut Tx, rx: &mut RxQ, n: usize) {
    for _ in 0..n {
        assert!(inject(sim, rx, &test_frame(100)).is_some());
        let (_buf, _h) = transmit(sim, tx, &test_frame(60));
        sim.tick();
    }
}

#[test]
fn full_duplex_update_accumulates_and_returns_deltas() {
    let (sim, mut ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    // A collision count the full-duplex plan must not read.
    sim.with_device(|m, _| m.count(r::COLC, 3));
    traffic(&sim, &mut tx, &mut rx, 4);
    let d = sim.run(ctrl.update_stats(&sim)).expect("update");
    let s = *ctrl.stats();
    assert_eq!((s.gprc, s.gptc, s.tpt), (4, 4, 4));
    assert!(s.gorc >= 400 && s.gotc >= 240, "{s:?}");
    assert_eq!(s.colc, 0, "COLC is read in half duplex only");
    assert_eq!(
        d,
        Deltas {
            collisions: 0,
            tx_packets: 4,
            gorc: s.gorc as u32,
            gotc: s.gotc as u32,
        }
    );
    // Clear-on-read: the counters the update read are zero, COLC is not.
    assert_eq!(sim.with_device(|m, _| m.reg(r::GPRC)), 0);
    assert_eq!(sim.with_device(|m, _| m.reg(r::COLC)), 3);
    // A second update adds only what happened since.
    traffic(&sim, &mut tx, &mut rx, 1);
    let d = sim.run(ctrl.update_stats(&sim)).expect("update");
    assert_eq!(
        (d.tx_packets, ctrl.stats().tpt, ctrl.stats().gprc),
        (1, 5, 5)
    );
}

#[test]
fn half_duplex_reads_the_mac_collision_counters_but_not_tncrs_on_82574() {
    let (sim, mut ctrl, _tx, _rx, _bufs) = live(ModelConfig {
        half_duplex: true,
        ..ModelConfig::default()
    });
    assert_eq!(ctrl.link().duplex, Some(e1000e::mac::Duplex::Half));
    sim.with_device(|m, _| {
        m.count(r::SCC, 1);
        m.count(r::ECOL, 2);
        m.count(r::MCC, 3);
        m.count(r::LATECOL, 4);
        m.count(r::DC, 5);
        m.count(r::COLC, 6);
        m.count(r::TNCRS, 7);
    });
    let d = sim.run(ctrl.update_stats(&sim)).expect("update");
    let s = *ctrl.stats();
    assert_eq!(
        (s.scc, s.ecol, s.mcc, s.latecol, s.dc, s.colc, s.tncrs),
        (1, 2, 3, 4, 5, 6, 0)
    );
    assert_eq!(d.collisions, 6);
    // "this stat has invalid values" on 82574/82583: left unread.
    assert_eq!(sim.with_device(|m, _| m.reg(r::TNCRS)), 7);
    let net = s.net();
    assert_eq!(
        (net.collisions, net.tx_errors, net.tx_aborted_errors),
        (6, 6, 2)
    );
    // The deltas drive adaptive IFS as the watchdog does.
    ctrl.update_adaptive(d.collisions, d.tx_packets);
}

#[test]
fn no_link_reads_nothing() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.count(r::CRCERRS, 9));
    let before = sim.trace().len();
    let d = sim.run(ctrl.update_stats(&sim)).expect("update");
    assert_eq!(d, Deltas::default());
    assert_eq!(*ctrl.stats(), HwStats::default());
    assert_eq!(
        sim.trace().len(),
        before,
        "no register access without a link"
    );
    assert_eq!(sim.with_device(|m, _| m.reg(r::CRCERRS)), 9);
}

#[test]
fn a_device_gone_mid_update_leaves_the_totals_alone() {
    let (sim, mut ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    traffic(&sim, &mut tx, &mut rx, 2);
    sim.run(ctrl.update_stats(&sim)).expect("update");
    let kept = *ctrl.stats();
    sim.with_device(|m, _| m.vanish());
    assert_eq!(sim.run(ctrl.update_stats(&sim)), Err(e1000e::Error::Gone));
    assert_eq!(*ctrl.stats(), kept);
}
