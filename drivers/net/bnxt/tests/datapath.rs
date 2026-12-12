//! The data path against the model: sends of every BD shape, receives
//! with and without aggregation buffers, many passes around every ring
//! (valid bits, P7 epochs), notification routing on P5+, vectors before
//! P5, and errors the device reports.

mod common;

use bnxt::quirks::Gen;
use bnxt::wire::cmpl::rx_err;
use bnxt::{Notice, TxError, TxFlags};
use bnxt_model::{Fault as MFault, ModelConfig};
use common::*;
use hw::Segment;

fn loopback(chip_num: u16) -> ModelConfig {
    ModelConfig {
        loopback: true,
        ..chip(chip_num)
    }
}

#[test]
fn hundreds_of_frames_wrap_every_ring_on_every_generation() {
    for chip_num in [P3, P4, P5, P7] {
        let (sim, mut ctrl) = world(loopback(chip_num));
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl, false);
        let mac = ctrl.detected().mac().octets();
        for i in 0..300usize {
            let len = 60 + (i * 37) % 1400;
            let data = frame(mac, len, i as u8);
            let (_b, seg) = tx_buf(&sim, &data);
            eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
            sim.tick();
            let d = eth.tx.reap(&sim).expect("tx done").unwrap();
            assert_eq!(d.freed, 1);
            let r = eth.rx.receive(&sim).expect("rx").unwrap();
            assert_eq!(read_back(&eth.bufs[usize::from(r.slot)], len), data);
            assert!(r.l4_csum_ok && r.rss_hash.is_some());
            eth.refill(&sim);
            eth.tx.update(&sim);
            eth.rx.update(&sim);
        }
        assert_eq!(
            sim.with_device(|m, _| m.db_errors()),
            0,
            "chip {chip_num:#x}: doorbell format, epoch or overflow"
        );
        assert_eq!(sim.with_device(|m, _| m.sent().len()), 300);
    }
}

#[test]
fn long_bds_carry_offloads_and_extra_buffers() {
    let (sim, mut ctrl) = world(loopback(P5));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let mac = ctrl.detected().mac().octets();
    let data = frame(mac, 1000, 9);
    let (_a, s0) = tx_buf(&sim, &data[..100]);
    let (_b, s1) = tx_buf(&sim, &data[100..600]);
    let (_c, s2) = tx_buf(&sim, &data[600..]);
    let h = eth
        .tx
        .transmit(
            &sim,
            &[s0, s1, s2],
            TxFlags {
                l4_csum: true,
                ip_csum: true,
                vlan: None,
            },
        )
        .unwrap();
    assert_eq!(h.bds, 4, "long BD (two slots) and two short BDs");
    sim.tick();
    let d = eth.tx.reap(&sim).unwrap().unwrap();
    assert_eq!((d.freed, d.head), (4, 4));
    assert_eq!(sim.with_device(|m, _| m.sent()[0].clone()), data);
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    assert_eq!(usize::from(r.len), 1000);
    assert_eq!(read_back(&eth.bufs[usize::from(r.slot)], 1000), data);
}

#[test]
fn jumbo_frames_spill_into_aggregation_buffers() {
    for chip_num in [P4, P5] {
        let (sim, mut ctrl) = world(chip(chip_num));
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl, true);
        let mac = ctrl.detected().mac().octets();
        let data = frame(mac, 9000, 4);
        assert!(sim.with_device(|m, cx| m.inject_frame(cx, &data)));
        let r = eth.rx.receive(&sim).expect("frame").unwrap();
        assert_eq!((usize::from(r.len), r.agg_bufs), (BUF, 2));
        let mut got = read_back(&eth.bufs[usize::from(r.slot)], BUF);
        while let Some(a) = eth.rx.take_agg(&sim) {
            let a = a.unwrap();
            got.extend(read_back(
                &eth.agg_bufs[usize::from(a.slot)],
                usize::from(a.len),
            ));
        }
        assert_eq!(got, data);
        eth.refill(&sim);
        assert_eq!(sim.with_device(|m, _| m.db_errors()), 0);
    }
}

#[test]
fn unfiltered_frames_are_dropped_and_broadcast_accepted() {
    let (sim, mut ctrl) = world(chip(P5));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    assert!(!sim.with_device(|m, cx| m.inject_frame(cx, &frame([2, 0, 0, 0, 0, 1], 64, 0))));
    assert!(eth.rx.receive(&sim).is_none());
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &frame([0xff; 6], 64, 0))));
    assert!(eth.rx.receive(&sim).unwrap().is_ok());
}

#[test]
fn a_crc_error_is_reported_for_the_frame() {
    let (sim, mut ctrl) = world(chip(P5));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    sim.with_device(|m, _| m.inject(MFault::RxCrc));
    let mac = ctrl.detected().mac().octets();
    assert!(sim.with_device(|m, cx| m.inject_frame(cx, &frame(mac, 64, 0))));
    let r = eth.rx.receive(&sim).unwrap().unwrap();
    assert_eq!(r.error, Some(rx_err::CRC));
}

#[test]
fn p5_notifications_route_by_handle() {
    for chip_num in [P5, P7] {
        let (sim, mut ctrl) = world(loopback(chip_num));
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl, false);
        let mac = ctrl.detected().mac().octets();
        for round in 0..20u8 {
            let (_b, seg) = tx_buf(&sim, &frame(mac, 200, round));
            eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
            sim.tick();
            assert_eq!(sim.asserted_vectors(), [1], "the NQ's vector");
            let mut nq = eth.nq.take().unwrap();
            let mut seen = (0, 0);
            while let Some(n) = nq.poll(&sim) {
                match n {
                    Notice::Cq { handle, toggle } if handle == TX_HANDLE => {
                        eth.tx.note_toggle(toggle);
                        while let Some(d) = eth.tx.reap(&sim) {
                            d.unwrap();
                            seen.0 += 1;
                        }
                        eth.tx.rearm(&sim);
                    }
                    Notice::Cq { handle, toggle } if handle == RX_HANDLE => {
                        eth.rx.note_toggle(toggle);
                        while let Some(r) = eth.rx.receive(&sim) {
                            r.unwrap();
                            seen.1 += 1;
                        }
                        eth.refill(&sim);
                        eth.rx.rearm(&sim);
                    }
                    other => panic!("{other:?}"),
                }
            }
            nq.arm(&sim);
            eth.nq = Some(nq);
            assert_eq!(seen, (1, 1));
            assert_eq!(sim.asserted_vectors(), [0u16; 0]);
        }
        assert_eq!(
            sim.with_device(|m, _| m.db_errors()),
            0,
            "toggles and epochs (chip {chip_num:#x})"
        );
    }
}

#[test]
fn legacy_completion_rings_raise_their_own_vectors() {
    let (sim, mut ctrl) = world(loopback(P4));
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.detected().generation, Gen::P4);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let mac = ctrl.detected().mac().octets();
    let (_b, seg) = tx_buf(&sim, &frame(mac, 64, 1));
    eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    // TX completion ring on vector 1, RX on vector 2.
    assert_eq!(sim.asserted_vectors(), [1, 2]);
    eth.tx.reap(&sim).unwrap().unwrap();
    eth.tx.rearm(&sim);
    eth.rx.receive(&sim).unwrap().unwrap();
    eth.rx.rearm(&sim);
    assert_eq!(sim.asserted_vectors(), [0u16; 0]);
}

#[test]
fn a_full_ring_and_bad_sends_are_refused() {
    let (sim, mut ctrl) = world(chip(P5));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let seg = Segment::new(hw::BusAddr(0x1000), 64);
    let slots = (1u32 << LOG_Q) - 1;
    for _ in 0..slots {
        eth.tx.post(&[seg], TxFlags::default()).unwrap();
    }
    assert_eq!(eth.tx.post(&[seg], TxFlags::default()), Err(TxError::Full));
    assert_eq!(eth.tx.free(), 0);
    let mut fresh = bnxt::TxQueue::new(
        sim.alloc(bnxt::TxQueue::<B1, D>::ring_bytes(4), 4096),
        sim.alloc(bnxt::TxQueue::<B1, D>::cq_bytes(4), 4096),
        bar1(&sim),
        4,
        4,
    )
    .unwrap();
    assert_eq!(
        fresh.post(&[seg], TxFlags::default()),
        Err(TxError::NotAllocated)
    );
}

#[test]
fn queues_move_between_contexts_by_their_indices() {
    let (sim, mut ctrl) = world(loopback(P7));
    bring_up(&sim, &mut ctrl);
    let mut eth = open_eth(&sim, &mut ctrl, false);
    let mac = ctrl.detected().mac().octets();
    for i in 0..40u8 {
        let (_b, seg) = tx_buf(&sim, &frame(mac, 80, i));
        eth.tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
        sim.tick();
        eth.tx.reap(&sim).unwrap().unwrap();
        eth.rx.receive(&sim).unwrap().unwrap();
        eth.refill(&sim);
        eth.tx.update(&sim);
        eth.rx.update(&sim);
    }
    // Hand the TX queue to "another context": its buffers plus numbers.
    let (ids, st, lq, lc) = (
        eth.tx.ids().unwrap(),
        eth.tx.state(),
        eth.tx.log_size(),
        eth.tx.cq_log_size(),
    );
    let (ring, cq) = eth.tx.into_buffers();
    let mut tx = bnxt::TxQueue::from_parts(ring, cq, bar1(&sim), lq, lc, ids, st).unwrap();
    let (_b, seg) = tx_buf(&sim, &frame(mac, 80, 99));
    tx.transmit(&sim, &[seg], TxFlags::default()).unwrap();
    sim.tick();
    tx.reap(&sim).unwrap().unwrap();
    assert_eq!(sim.with_device(|m, _| m.db_errors()), 0);
}
