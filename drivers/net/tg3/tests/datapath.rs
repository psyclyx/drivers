//! The data path against the model: transmit and completion through the
//! status block, receive through the return ring, the tagged interrupt
//! protocol, offload encodings, and the ring limits.

#![allow(clippy::many_single_char_names)]

mod common;

use common::*;
use hw::BusAddr;
use sim::DmaBuffer;
use tg3::tx::{Segment, TxError};
use tg3::wire::tx::flag;
use tg3::{Rx, RxVerdict, TxOffload, TxOpts};
use tg3_model::{Chip, Fault};

const CHIPS: [Chip; 3] = [Chip::Bcm5720, Chip::Bcm5761, Chip::Bcm5751];

fn frame_in(l: &Live, bytes: &[u8]) -> Dma {
    let mut b = l.sim.alloc(bytes.len(), 64);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, bytes.len());
    b
}

#[test]
fn transmit_is_sent_and_completed_through_the_status_block() {
    for chip in CHIPS {
        let mut l = live(model(chip));
        let f = test_frame(300);
        let b = frame_in(&l, &f);
        let seg = Segment::new(b.bus_addr(), f.len() as u32);
        let h =
            l.tx.transmit(&l.sim, core::iter::once(seg), TxOpts::default())
                .expect("transmit");
        assert_eq!(h.count, 1);
        assert!(!l.tx.done(&h));
        let sent = l.sim.with_device(|m, _| m.take_transmitted());
        assert_eq!(sent.len(), 1, "{chip:?}");
        assert_eq!(sent[0].bytes, f);
        assert_eq!(u32::from(sent[0].flags) & flag::END, flag::END);
        let s = l.sb.read(&l.sim);
        assert_eq!(l.tx.complete(s.tx_consumer), Some(1));
        assert!(l.tx.done(&h));
        assert_eq!(l.tx.in_flight(), 0);
    }
}

#[test]
fn a_frame_over_several_segments_is_one_frame() {
    let mut l = live(model(Chip::Bcm5720));
    let f = test_frame(1000);
    let parts: Vec<Dma> = f.chunks(300).map(|c| frame_in(&l, c)).collect();
    let segs: Vec<Segment> = parts
        .iter()
        .zip(f.chunks(300))
        .map(|(b, c)| Segment::new(b.bus_addr(), c.len() as u32))
        .collect();
    let opts = l
        .ctrl
        .tx_opts(TxOffload::Csum, Some(7), f.len() as u32)
        .unwrap();
    let h =
        l.tx.transmit(&l.sim, segs.iter().copied(), opts)
            .expect("transmit");
    assert_eq!(h.count, 4);
    let sent = l.sim.with_device(|m, _| m.take_transmitted());
    assert_eq!(sent.len(), 1);
    assert_eq!(sent[0].bytes, f);
    assert_eq!(sent[0].bds, 4);
    assert_eq!(
        u32::from(sent[0].flags) & (flag::TCPUDP_CSUM | flag::VLAN),
        flag::TCPUDP_CSUM | flag::VLAN
    );
    assert_eq!(sent[0].vlan, 7);
    let s = l.sb.read(&l.sim);
    assert_eq!(l.tx.complete(s.tx_consumer), Some(4));
    assert!(l.tx.done(&h));
}

#[test]
fn tso_encodings_reach_the_bd() {
    let mut l = live(model(Chip::Bcm5720));
    let f = test_frame(4000);
    let b = frame_in(&l, &f);
    let opts = l
        .ctrl
        .tx_opts(
            TxOffload::Tso {
                mss: 1448,
                hdr_len: 52,
                ihl: 5,
                tcp_opt_len: 12,
                ipv6: false,
            },
            None,
            4000,
        )
        .unwrap();
    l.tx.transmit(
        &l.sim,
        core::iter::once(Segment::new(b.bus_addr(), 4000)),
        opts,
    )
    .expect("transmit");
    let sent = l.sim.with_device(|m, _| m.take_transmitted());
    assert_eq!(tg3::wire::tx::tso3_hdr_len(sent[0].flags, sent[0].mss), 52);
    assert_eq!(sent[0].mss & 0x3fff, 1448);
    // The 5751 refuses long TSO headers (TSO_BUG) and the 5720 A0... no;
    // a chip without TSO refuses TSO.
    let l5751 = live(model(Chip::Bcm5751));
    assert!(
        l5751
            .ctrl
            .tx_opts(
                TxOffload::Tso {
                    mss: 1448,
                    hdr_len: 70,
                    ihl: 5,
                    tcp_opt_len: 40,
                    ipv6: false
                },
                None,
                4000
            )
            .is_err()
    );
}

#[test]
fn refusals_write_nothing() {
    let mut l = live(model(Chip::Bcm5720));
    // An 8-byte segment hits SHORT_DMA_BUG.
    let b = l.sim.alloc(64, 64);
    let segs = [Segment::new(b.bus_addr(), 8)];
    assert_eq!(
        l.tx.transmit(&l.sim, segs.iter().copied(), TxOpts::default()),
        Err(TxError::HwBug)
    );
    // A segment crossing 4 GiB.
    let segs = [Segment::new(BusAddr(0x1_ffff_fff0), 64)];
    assert_eq!(
        l.tx.transmit(&l.sim, segs.iter().copied(), TxOpts::default()),
        Err(TxError::HwBug)
    );
    assert_eq!(l.tx.in_flight(), 0);
    assert_eq!(l.sim.with_device(|m, _| m.take_transmitted()), []);
}

#[test]
fn the_ring_fills_and_drains() {
    let mut l = live(model(Chip::Bcm5761));
    let f = test_frame(60);
    let b = frame_in(&l, &f);
    let seg = Segment::new(b.bus_addr(), 60);
    let free = l.tx.free();
    let mut handles = Vec::new();
    for _ in 0..free {
        handles.push(
            l.tx.enqueue(core::iter::once(seg), TxOpts::default())
                .expect("room"),
        );
    }
    assert!(matches!(
        l.tx.enqueue(core::iter::once(seg), TxOpts::default()),
        Err(TxError::RingFull { need: 1, free: 0 })
    ));
    assert!(l.tx.should_stop());
    l.tx.ring_doorbell(&l.sim);
    let s = l.sb.read(&l.sim);
    assert_eq!(l.tx.complete(s.tx_consumer), Some(free));
    assert!(handles.iter().all(|h| l.tx.done(h)));
    assert!(l.tx.should_wake());
    assert_eq!(
        l.sim.with_device(|m, _| m.take_transmitted()).len(),
        free as usize
    );
}

#[test]
fn receive_delivers_and_reposts() {
    for chip in CHIPS {
        let mut l = live(model(chip));
        for round in 0..3 * PENDING as usize {
            let f = udp_frame(100 + round);
            let r = l.inject(&f).expect("received");
            let Rx::Frame { verdict, .. } = r else {
                panic!("{r:?}")
            };
            assert!(
                matches!(
                    verdict,
                    RxVerdict::Deliver {
                        csum_ok: true,
                        vlan: None,
                        ..
                    }
                ),
                "{chip:?}: {verdict:?}"
            );
            assert_eq!(l.rx_bytes(&r), f);
            l.repost(&r);
        }
        assert_eq!(l.rx.posted(), PENDING);
    }
}

#[test]
fn vlan_tags_are_stripped_and_errors_dropped() {
    let mut l = live(model(Chip::Bcm5720));
    let mut f = test_frame(100);
    let mut t = f.clone();
    t.resize(f.len() + 4, 0);
    let n = eth::frame::insert_tag(&mut t, f.len(), 0x8100, 0x0123).unwrap();
    t.truncate(n);
    let r = l.inject(&t).expect("received");
    let Rx::Frame { verdict, .. } = r else {
        panic!()
    };
    assert!(
        matches!(
            verdict,
            RxVerdict::Deliver {
                vlan: Some(0x0123),
                ..
            }
        ),
        "{verdict:?}"
    );
    assert_eq!(l.rx_bytes(&r), f);
    l.repost(&r);
    l.sim.with_device(|m, _| m.inject(Fault::RxCrcError));
    f[20] ^= 1;
    let r = l.inject(&f).expect("received");
    let Rx::Frame { verdict, .. } = r else {
        panic!()
    };
    assert!(matches!(verdict, RxVerdict::Drop { .. }), "{verdict:?}");
    l.repost(&r);
}

#[test]
fn foreign_frames_are_filtered() {
    let mut l = live(model(Chip::Bcm5720));
    let mut f = test_frame(100);
    f[0..6].copy_from_slice(&[0x02, 0, 0, 0, 0, 9]);
    assert!(!l.sim.with_device(|m, cx| m.inject_frame(cx, &f)));
    // Multicast is rejected until the hash admits it.
    f[0..6].copy_from_slice(&[0x01, 0x00, 0x5e, 0x00, 0x00, 0x01]);
    assert!(!l.sim.with_device(|m, cx| m.inject_frame(cx, &f)));
    let mc = [0x01, 0x00, 0x5e, 0x00, 0x00, 0x01];
    l.ctrl.set_rx_filter(
        &l.sim,
        tg3::RxFilter {
            mc_hash: tg3::mac::mc_hash([&mc]),
            ..tg3::RxFilter::default()
        },
    );
    assert!(l.sim.with_device(|m, cx| m.inject_frame(cx, &f)));
}

#[test]
fn tagged_interrupts_follow_the_mailbox() {
    let mut l = live(model(Chip::Bcm5720));
    // Bring the interrupt state to "processed everything".
    let s = l.sb.read(&l.sim);
    l.irq.enable(s.tag);
    assert!(!l.sim.irq_asserted());
    assert_eq!(l.irq.take_irq(), tg3::Irq::default());
    let f = udp_frame(64);
    assert!(l.sim.with_device(|m, cx| m.inject_frame(cx, &f)));
    assert!(l.sim.irq_asserted());
    let ev = l.irq.take_irq();
    assert!(ev.ours && !ev.gone);
    assert!(!l.sim.irq_asserted(), "the mailbox write masks the line");
    let s = l.sb.read(&l.sim);
    let r = l.rx.receive(&l.sim, s.rx_producer).expect("frame");
    l.repost(&r);
    // The repost does not change the tag; enabling with it leaves the line low.
    let s2 = l.sb.read(&l.sim);
    l.irq.enable(s2.tag);
    assert!(!l.sim.irq_asserted());
    // A stale tag interrupts again at once.
    l.irq.enable(s2.tag.wrapping_sub(1));
    assert!(l.sim.irq_asserted());
}

#[test]
fn the_status_block_reports_a_chip_error() {
    let l = live(model(Chip::Bcm5720));
    l.sim.with_device(|m, _| m.inject(Fault::DmaError));
    let f = udp_frame(64);
    assert!(l.sim.with_device(|m, cx| m.inject_frame(cx, &f)));
    let s = l.sb.read(&l.sim);
    assert!(s.error());
    assert!(matches!(
        l.ctrl.process_error(),
        Err(tg3::Error::Device(tg3::Fault::Chip { .. }))
    ));
}

#[test]
fn statistics_accumulate_from_clear_on_read_registers() {
    let mut l = live(model(Chip::Bcm5720));
    let mut stats = tg3::wire::stats::Stats::default();
    let f = test_frame(200);
    let b = frame_in(&l, &f);
    for _ in 0..3 {
        l.tx.transmit(
            &l.sim,
            core::iter::once(Segment::new(b.bus_addr(), 200)),
            TxOpts::default(),
        )
        .unwrap();
    }
    let r = l.inject(&udp_frame(80)).unwrap();
    l.repost(&r);
    l.ctrl.fetch_stats(&mut stats);
    assert_eq!(stats.tx_ucast_packets, 3);
    assert_eq!(stats.tx_octets, 600);
    assert_eq!(stats.rx_ucast_packets, 1);
    l.ctrl.fetch_stats(&mut stats);
    assert_eq!(stats.tx_packets(), 3, "clear on read: no double count");
}
