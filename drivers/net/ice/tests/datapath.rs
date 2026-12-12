//! The data path against the model: frames out and in, offloads, multi-
//! buffer frames, loopback, queue interrupts, moving queues.

mod common;

use common::*;
use ice::rx::{Rx, RxQueue};
use ice::tx::{Headers, L4, Offload, TxFlags, TxQueue};
use ice::wire::desc::{IIPT_IPV4_CSUM, L4T_TCP, RxChecksum, Tso, TxCmd};
use ice_model::ModelConfig;

#[test]
fn a_frame_each_way() {
    let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    let (_b, h) = transmit(&sim, &mut tx, &f, TxFlags::default());
    let out = sim.with_device(|m, _| m.take_transmitted()).expect("sent");
    assert_eq!(out.bytes, f);
    assert_eq!(out.queue, 0);
    assert!(tx.reclaim(&sim, &h));
    let g = test_frame(200);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &g) else {
        panic!("no frame");
    };
    assert!(fr.eop);
    assert_eq!(frame_bytes(&bufs, &fr), g);
    assert_eq!(fr.checksum, RxChecksum::None);
    assert!(rx.post(hw::DmaBuffer::bus_addr(&bufs[fr.slot.0 as usize])));
}

#[test]
fn vlan_insertion_and_tso_reach_the_wire() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(100);
    let (_b, h) = transmit(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            vlan: Some(0x123),
            ..TxFlags::default()
        },
    );
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(out.bytes[12..16], [0x81, 0x00, 0x01, 0x23]);
    // the package supports double VLAN mode: the tag is the outer one, in
    // the context descriptor's L2TAG2
    assert!(tx.vlan_l2tag2());
    assert!(!out.cmd.is_set(TxCmd::IL2TAG1));
    assert_eq!(out.outer_vlan, Some(0x123));
    assert_eq!(h.count, 2);
    assert!(tx.reclaim(&sim, &h));
    let headers = Headers {
        l2: 14,
        l3: 20,
        l4_len: 20,
        ipv4: true,
        l4: L4::Tcp,
    };
    let big = test_frame(54 + 6000);
    let (_b, h) = transmit(
        &sim,
        &mut tx,
        &big,
        TxFlags {
            vlan: None,
            offload: Offload::Tso { headers, mss: 1448 },
        },
    );
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(
        out.tso,
        Some(Tso {
            len: 6000,
            mss: 1448
        })
    );
    assert_eq!(out.cmd.get(TxCmd::IIPT), IIPT_IPV4_CSUM);
    assert_eq!(out.cmd.get(TxCmd::L4T), L4T_TCP);
    assert_eq!(out.bytes.len(), big.len());
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn jumbo_frames_span_buffers() {
    let mcfg = ModelConfig::default();
    let mut c = config(&mcfg);
    c.max_frame = 9018;
    let (sim, mut ctrl) = world_with(mcfg, c);
    bring_up(&sim, &mut ctrl);
    let (_tx, mut rx, bufs) = queue_pair(&sim, &mut ctrl, 0);
    let g = test_frame(5000);
    let mut got = Vec::new();
    let Some(Rx::Frame(a)) = inject(&sim, &mut rx, &g) else {
        panic!()
    };
    assert!(!a.eop);
    got.extend(frame_bytes(&bufs, &a));
    while let Some(Rx::Frame(p)) = rx.receive(&sim) {
        got.extend(frame_bytes(&bufs, &p));
        if p.eop {
            break;
        }
    }
    assert_eq!(got, g);
}

#[test]
fn unknown_destinations_and_empty_rings_drop() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let stranger = frame([0x02, 9, 9, 9, 9, 9], PEER, 0x88B5, &[0; 50]);
    assert!(!sim.with_device(|m, cx| m.inject_frame(cx, &stranger)));
    assert_eq!(sim.with_device(|m, _| m.rx_missed()), 1);
    // broadcast is filtered in
    let b = frame([0xff; 6], PEER, 0x0806, &[0; 46]);
    assert!(matches!(inject(&sim, &mut rx, &b), Some(Rx::Frame(_))));
    // hardware sees the tail rounded down to 8 (56 of 63 posted): it
    // fills those, then misses
    let mut n = 1;
    while sim.with_device(|m, cx| m.inject_frame(cx, &b)) {
        assert!(rx.receive(&sim).is_some());
        n += 1;
    }
    assert_eq!(n, 56);
}

#[test]
fn loopback_and_queue_interrupts() {
    let cfg = ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    };
    let (sim, ctrl, mut tx, mut rx, bufs) = live(cfg);
    let irq = ctrl.irq_handle(0);
    irq.rearm();
    irq.rearm_vector(1);
    let f = test_frame(128);
    let (_b, h) = transmit(&sim, &mut tx, &f, TxFlags::default());
    assert_eq!(sim.asserted_vectors(), [1]);
    let Some(Rx::Frame(fr)) = rx.receive(&sim) else {
        panic!("looped back")
    };
    assert_eq!(frame_bytes(&bufs, &fr), f);
    assert!(tx.reclaim(&sim, &h));
    irq.rearm_vector(1);
    assert_eq!(sim.asserted_vectors(), []);
}

#[test]
fn checksummed_ipv4_is_reported() {
    let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    let mut ip = vec![
        0x45, 0, 0, 40, 0, 0, 0, 0, 64, 6, 0, 0, 10, 0, 0, 1, 10, 0, 0, 2,
    ];
    ip.extend_from_slice(&[0u8; 26]);
    let f = frame(MAC, PEER, 0x0800, &ip);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &f) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::Good);
    assert_eq!(frame_bytes(&bufs, &fr), f);
    let headers = Headers {
        l2: 14,
        l3: 20,
        l4_len: 20,
        ipv4: true,
        l4: L4::Tcp,
    };
    let (_b, _h) = transmit(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            vlan: None,
            offload: Offload::Checksum(headers),
        },
    );
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(out.cmd.get(TxCmd::L4T), L4T_TCP);
}

#[test]
fn queues_move_between_contexts_as_buffer_and_state() {
    let (sim, ctrl, mut tx, rx, bufs) = live(ModelConfig::default());
    let f = test_frame(64);
    let (_b, h) = transmit(&sim, &mut tx, &f, TxFlags::default());
    let (ts, node) = (tx.state(), tx.node());
    let (tbuf, tregs) = tx.into_buffers();
    let mut tx = TxQueue::from_parts(tbuf, tregs, 0, RING, ts, node).expect("tx state");
    assert!(tx.reclaim(&sim, &h));
    let rs = rx.state();
    let opts = rx.options();
    let (rbuf, rregs) = rx.into_buffers();
    let mut rx = RxQueue::from_parts(rbuf, rregs, 0, RING, opts, rs).expect("rx state");
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &f) else {
        panic!()
    };
    assert_eq!(frame_bytes(&bufs, &fr), f);
    let _ = ctrl;
}
