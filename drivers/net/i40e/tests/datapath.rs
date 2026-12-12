//! The data path over the model: frames out and in, multi-buffer frames,
//! offload fields, head write-back reclaim, the legacy queue cause.

mod common;

use common::*;
use i40e::regs::Icr0;
use i40e::rx::Rx;
use i40e::tx::{Csum, L4, Offload, Segment, TxError, TxFlags};
use i40e::wire::tx::{cmd, ctx_cmd, offset};
use i40e_model::ModelConfig;
use proptest::prelude::*;
use sim::DmaBuffer;

#[test]
fn a_frame_each_way() {
    let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    let t = sim.with_device(|m, _| m.take_transmitted()).expect("sent");
    assert_eq!(t.bytes, f);
    assert_eq!(t.cmd, cmd::ICRC | cmd::EOP | cmd::RS);
    assert_eq!(tx.hw_head(), 1);
    assert!(tx.reclaim(&sim, &h));
    let g = test_frame(200);
    let posted = posted_addrs(&bufs);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &g) else {
        panic!("no frame")
    };
    assert!(fr.eop);
    assert_eq!(frame_bytes(&bufs, &posted, &fr), g);
}

#[test]
fn a_jumbo_frame_spans_buffers() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let g = test_frame(5000);
    let posted = posted_addrs(&bufs);
    sim.with_device(|m, cx| assert!(m.inject_frame(cx, &g)));
    let mut got = Vec::new();
    loop {
        let Some(Rx::Frame(f)) = rx.receive(&sim) else {
            panic!("short frame")
        };
        got.extend(frame_bytes(&bufs, &posted, &f));
        if f.eop {
            break;
        }
    }
    assert_eq!(got, g);
}

#[test]
fn foreign_unicast_is_filtered() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let f = frame([0x02, 0, 0, 0, 0, 9], PEER, 0x0800, &[0; 50]);
    sim.with_device(|m, cx| assert!(!m.inject_frame(cx, &f)));
    assert_eq!(rx.receive(&sim), None);
    let b = frame([0xff; 6], PEER, 0x0806, &[0; 50]);
    sim.with_device(|m, cx| assert!(m.inject_frame(cx, &b)));
    assert!(matches!(rx.receive(&sim), Some(Rx::Frame(_))));
}

#[test]
fn offloads_reach_the_descriptors() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let csum = Csum {
        ipv4: true,
        mac_len: 14,
        ip_len: 20,
        l4: L4::Tcp { hdr_len: 20 },
    };
    let f = test_frame(4000);
    let flags = TxFlags {
        vlan: Some(100),
        offload: Offload::Tso { csum, mss: 1448 },
    };
    let (_b, h) = transmit_with(&sim, &mut tx, &f, flags);
    assert_eq!(h.count, 2);
    let t = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(t.vlan, Some(100));
    assert_eq!(t.offset, offset(14, 20, 20));
    assert_eq!(t.cmd & cmd::IIPT_IPV4_CSUM, cmd::IIPT_IPV4_CSUM);
    let c = t.context.expect("context descriptor");
    assert_eq!((c.cmd, c.mss, c.tso_len), (ctx_cmd::TSO, 1448, 4000 - 54));
    assert!(tx.reclaim(&sim, &h));
    let udp = TxFlags {
        vlan: None,
        offload: Offload::Checksum(Csum {
            ipv4: false,
            mac_len: 14,
            ip_len: 40,
            l4: L4::Udp,
        }),
    };
    let _k = transmit_with(&sim, &mut tx, &test_frame(120), udp);
    let t = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(
        t.cmd & (cmd::IIPT_IPV6 | cmd::L4T_EOFT_UDP),
        cmd::IIPT_IPV6 | cmd::L4T_EOFT_UDP
    );
    assert!(t.context.is_none());
}

#[test]
fn the_ring_fills_and_drains() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let mut buf = sim.alloc(64, 64);
    buf.write_bytes(0, &test_frame(60));
    buf.sync_for_device(0, 60);
    let seg = Segment::new(buf.bus_addr(), 60);
    let mut handles = Vec::new();
    loop {
        match tx.enqueue(core::iter::once(seg), TxFlags::default()) {
            Ok(h) => handles.push(h),
            Err(TxError::RingFull { .. }) => break,
            Err(e) => panic!("{e:?}"),
        }
    }
    assert_eq!(handles.len(), RING as usize - 5);
    tx.ring_doorbell(&sim);
    for h in &handles {
        assert!(tx.reclaim(&sim, h));
    }
    assert_eq!(tx.in_flight(), 0);
    assert!(tx.should_wake());
}

#[test]
fn legacy_mode_raises_queue_0_on_icr0() {
    let (sim, ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let irq = ctrl.irq_handle();
    let _ = irq.take_irq();
    irq.rearm();
    sim.with_device(|m, cx| assert!(m.inject_frame(cx, &test_frame(64))));
    assert!(sim.irq_asserted());
    let ev = irq.take_irq();
    assert!(ev.asserted && ev.queue_0 && !ev.adminq);
    assert!(ev.icr0.is_set(Icr0::QUEUE_0));
    assert!(matches!(rx.receive(&sim), Some(Rx::Frame(_))));
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]
    #[test]
    fn frames_round_trip(lens in prop::collection::vec(60usize..6000, 1..12)) {
        let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
        let posted = posted_addrs(&bufs);
        for len in lens {
            let f = test_frame(len);
            let (_b, h) = transmit(&sim, &mut tx, &f);
            let t = sim.with_device(|m, _| m.take_transmitted()).unwrap();
            prop_assert_eq!(&t.bytes, &f);
            prop_assert!(tx.reclaim(&sim, &h));
            sim.with_device(|m, cx| assert!(m.inject_frame(cx, &f)));
            let mut got = Vec::new();
            loop {
                let Some(Rx::Frame(fr)) = rx.receive(&sim) else { panic!("short") };
                got.extend(frame_bytes(&bufs, &posted, &fr));
                prop_assert!(rx.post(posted[fr.slot.0 as usize]));
                if fr.eop { break; }
            }
            rx.ring_doorbell(&sim);
            prop_assert_eq!(got, f);
        }
    }
}
