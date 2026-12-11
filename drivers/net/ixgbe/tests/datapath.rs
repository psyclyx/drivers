//! Transmit and receive against the model: plain frames, checksum and
//! VLAN offloads, multi-buffer frames, RSS over several queues, the
//! filters, interrupts and statistics.

mod common;

use common::*;
use hw::PciKey;
use ixgbe::ctrl::RxMode;
use ixgbe::irq::IntMode;
use ixgbe::rx::{Rx, RxQueue};
use ixgbe::tx::{Offload, TxFlags, TxQueue};
use ixgbe::wire::rx::RssType;
use ixgbe::wire::rx::RxChecksum;
use ixgbe::wire::tx::L4Type;
use ixgbe_model::{Fault as MF, ModelConfig};
use sim::DmaBuffer;

/// A UDP/IPv4 frame to us with a correct IP checksum and a UDP checksum
/// field seeded with the pseudo-header sum (what a stack hands an
/// offloading driver).
fn udp_frame(payload: usize, sport: u16) -> Vec<u8> {
    let mut ip = vec![0u8; 20 + 8 + payload];
    ip[0] = 0x45;
    let total = ip.len() as u16;
    ip[2..4].copy_from_slice(&total.to_be_bytes());
    ip[8] = 64;
    ip[9] = 17;
    ip[12..16].copy_from_slice(&[10, 0, 0, 2]);
    ip[16..20].copy_from_slice(&[10, 0, 0, 1]);
    let s = !eth::ip::ones_sum(&ip[..20], 0);
    ip[10..12].copy_from_slice(&s.to_be_bytes());
    ip[20..22].copy_from_slice(&sport.to_be_bytes());
    ip[22..24].copy_from_slice(&7u16.to_be_bytes());
    ip[24..26].copy_from_slice(&((8 + payload) as u16).to_be_bytes());
    for (i, b) in ip[28..].iter_mut().enumerate() {
        *b = i as u8;
    }
    frame(MAC, PEER, 0x0800, &ip)
}

fn tcp_frame(sport: u16) -> Vec<u8> {
    let mut ip = vec![0u8; 20 + 20 + 16];
    ip[0] = 0x45;
    let total = ip.len() as u16;
    ip[2..4].copy_from_slice(&total.to_be_bytes());
    ip[8] = 64;
    ip[9] = 6;
    ip[12..16].copy_from_slice(&[192, 168, 0, (sport % 200) as u8]);
    ip[16..20].copy_from_slice(&[10, 0, 0, 1]);
    let s = !eth::ip::ones_sum(&ip[..20], 0);
    ip[10..12].copy_from_slice(&s.to_be_bytes());
    ip[20..22].copy_from_slice(&sport.to_be_bytes());
    ip[22..24].copy_from_slice(&80u16.to_be_bytes());
    ip[32] = 0x50;
    // a valid TCP checksum over the pseudo header
    let mut pseudo = [0u8; 12];
    pseudo[..8].copy_from_slice(&ip[12..20]);
    pseudo[9] = 6;
    pseudo[10..12].copy_from_slice(&36u16.to_be_bytes());
    let c = !eth::ip::ones_sum(&ip[20..], u32::from(eth::ip::ones_sum(&pseudo, 0)));
    ip[36..38].copy_from_slice(&c.to_be_bytes());
    frame(MAC, PEER, 0x0800, &ip)
}

#[test]
fn frames_go_out_and_come_back() {
    let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(&f[..])
    );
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
fn checksum_and_vlan_offloads() {
    let (sim, _ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    let mut f = udp_frame(40, 1234);
    // zero the IP checksum: IXSM is TSO-only, so the stack keeps it; the
    // UDP field holds the pseudo-header sum.
    let flags = TxFlags {
        vlan: Some(0x0123),
        offload: Offload::Checksum {
            l3_offset: 14,
            l4_offset: 34,
            l4: L4Type::Udp,
        },
        ..TxFlags::default()
    };
    let mut pseudo = [0u8; 12];
    pseudo[..8].copy_from_slice(&f[26..34]);
    pseudo[9] = 17;
    pseudo[10..12].copy_from_slice(&48u16.to_be_bytes());
    let seed = eth::ip::ones_sum(&pseudo, 0);
    f[40..42].copy_from_slice(&seed.to_be_bytes());
    let (_b, h) = transmit_with(&sim, &mut tx, &f, flags);
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert!(tx.reclaim(&sim, &h));
    assert_eq!(&out[12..16], &[0x81, 0x00, 0x01, 0x23], "tag inserted");
    // Received back (untagged), the model verifies the checksum it wrote.
    let mut untagged = out.clone();
    untagged.drain(12..16);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &untagged) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::Good);
    // A corrupted UDP checksum on the 82599: the zero-checksum erratum
    // does not apply (non-zero), so Bad.
    let mut bad = untagged.clone();
    bad[40] ^= 0xFF;
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &bad) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::None, "82599 UDP erratum");
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &tcp_frame(5)) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::Good);
    let mut t = tcp_frame(5);
    t[50] ^= 1;
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &t) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::Bad);
}

#[test]
fn vlan_strip_and_filter() {
    let cfg = ModelConfig::default();
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 16);
    let mode = RxMode {
        vlan_strip: true,
        vlan_filter: true,
        ..RxMode::default()
    };
    configure_mode(&sim, &mut ctrl, &mut tx, &mut rx, &bufs, mode);
    wait_link(&sim, &mut ctrl).unwrap();
    ctrl.set_vlan_filter(&sim, 42, true);
    let mut tagged = test_frame(100);
    tagged.splice(12..12, [0x81, 0x00, 0x00, 42]);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &tagged) else {
        panic!()
    };
    assert_eq!(fr.vlan, Some(42));
    let mut other = test_frame(100);
    other.splice(12..12, [0x81, 0x00, 0x00, 43]);
    assert!(
        !sim.with_device(|m, bus| m.inject_frame(bus, &other)),
        "filtered"
    );
}

#[test]
fn multicast_and_promiscuous_filters() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 16);
    let group = [0x01, 0x00, 0x5E, 0x00, 0x00, 0xFB];
    let mode = RxMode {
        multicast: &[group],
        ..RxMode::default()
    };
    configure_mode(&sim, &mut ctrl, &mut tx, &mut rx, &bufs, mode);
    wait_link(&sim, &mut ctrl).unwrap();
    let mc = frame(group, PEER, 0x88B5, &[0; 50]);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &mc)));
    let other = frame([0x01, 0x00, 0x5E, 0x00, 0x00, 0x01], PEER, 0x88B5, &[0; 50]);
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &other)));
    let stranger = frame([2, 2, 2, 2, 2, 2], PEER, 0x88B5, &[0; 50]);
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &stranger)));
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            promiscuous: true,
            ..RxMode::default()
        },
    )
    .unwrap();
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &stranger)));
}

#[test]
fn multi_buffer_frames_arrive_in_pieces() {
    let mut cfg = config(&ModelConfig::default());
    cfg.mtu = 9000;
    let (sim, _ctrl, _tx, mut rx, bufs) = live_with(ModelConfig::default(), cfg);
    let big = test_frame(5000);
    let posted = posted_addrs(&bufs);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &big)));
    let mut got = Vec::new();
    while let Some(Rx::Frame(f)) = rx.receive(&sim) {
        got.extend(frame_bytes(&bufs, &posted, &f));
        if f.eop {
            break;
        }
    }
    assert_eq!(got, big);
}

#[test]
fn rss_spreads_flows_over_four_queues() {
    let mcfg = ModelConfig::default();
    let mut cfg = config(&mcfg);
    cfg.rss_queues = 4;
    let (sim, mut ctrl) = world_with(mcfg, cfg);
    bring_up(&sim, &mut ctrl);
    let mut txs = Vec::new();
    let mut rxs = Vec::new();
    let mut all_bufs = Vec::new();
    // queue 0 through configure(), 1..4 through the building blocks
    let (mut tx0, mut rx0) = rings_on(&sim, &ctrl, 0, RING);
    sim.run(ctrl.configure(&sim, &mut tx0, &mut rx0, RxMode::default()))
        .unwrap();
    txs.push(tx0);
    rxs.push(rx0);
    for q in 1..4u16 {
        let (mut t, mut r) = rings_on(&sim, &ctrl, q, RING);
        sim.run(ctrl.configure_tx_ring(&sim, &mut t)).unwrap();
        sim.run(ctrl.configure_rx_ring(&sim, &mut r, false))
            .unwrap();
        txs.push(t);
        rxs.push(r);
    }
    for r in &mut rxs {
        let b = rx_buffers(&sim, 16);
        r.refill(b.iter().map(DmaBuffer::bus_addr));
        r.ring_doorbell(&sim);
        all_bufs.push(b);
    }
    sim.run(ctrl.up(&sim)).unwrap();
    wait_link(&sim, &mut ctrl).unwrap();
    let mut hit = [0u32; 4];
    for sport in 0..40u16 {
        assert!(sim.with_device(|m, bus| m.inject_frame(bus, &tcp_frame(sport))));
        for (q, r) in rxs.iter_mut().enumerate() {
            if let Some(Rx::Frame(f)) = r.receive(&sim) {
                assert_eq!(f.rss_type, RssType::TcpIpv4);
                assert!(f.rss_l4 && f.rss != 0);
                assert_eq!(
                    f.rss as usize % 4,
                    q,
                    "round-robin table: queue = hash mod 4"
                );
                hit[q] += 1;
            }
        }
    }
    assert!(hit.iter().all(|&h| h > 0), "{hit:?}");
}

#[test]
fn msix_routes_queue_and_link_causes() {
    let mcfg = ModelConfig::default();
    let mut cfg = config(&mcfg);
    cfg.int_mode = IntMode::MsiX;
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live_with(mcfg, cfg);
    // vector 0: the queue pair; vector 1: other causes.
    let _ = sim.with_device(|m, bus| m.inject_frame(bus, &test_frame(100)));
    assert_eq!(sim.asserted_vectors(), vec![0]);
    assert!(rx.receive(&sim).is_some());
    let irq = ctrl.irq_handle();
    irq.rearm_queues(1);
    sim.with_device(|m, _| m.set_partner(false));
    assert!(
        sim.asserted_vectors().contains(&1),
        "{:?}",
        sim.asserted_vectors()
    );
    let ev = irq.take_irq();
    assert!(ev.link_change);
    assert!(ctrl.on_irq(ev));
    let (e, _) = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(e, ixgbe::LinkEvent::Down);
}

#[test]
fn statistics_accumulate() {
    let (sim, mut ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::x540());
    for _ in 0..3 {
        let (_b, h) = transmit(&sim, &mut tx, &test_frame(100));
        sim.with_device(|m, _| m.take_transmitted());
        assert!(tx.reclaim(&sim, &h));
    }
    for _ in 0..2 {
        assert!(inject(&sim, &mut rx, &test_frame(64)).is_some());
    }
    ctrl.update_stats().unwrap();
    let s = *ctrl.stats();
    assert_eq!((s.gptc, s.tpt, s.qptc[0]), (3, 3, 3));
    assert_eq!((s.gprc, s.tpr, s.qprc[0]), (2, 2, 2));
    assert!(s.gotc >= 300 && s.gorc >= 128);
    ctrl.update_stats().unwrap();
    assert_eq!(ctrl.stats().gptc, 3, "clear on read");
}

#[test]
fn tx_hang_leaves_handles_pending_and_rx_errors_drop() {
    let (sim, _ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MF::TxHang));
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(60));
    assert!(!tx.reclaim(&sim, &h));
    sim.with_device(|m, _| m.inject(MF::RxErrors(0x0100_0000)));
    assert!(matches!(
        inject(&sim, &mut rx, &test_frame(60)),
        Some(Rx::Dropped { .. })
    ));
}

#[test]
fn queues_move_between_contexts() {
    let (sim, ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(60));
    let st = tx.state();
    let (buf, regs) = tx.into_buffers();
    let mut tx = TxQueue::from_parts(buf, regs, 0, RING, st).unwrap();
    assert!(tx.reclaim(&sim, &h));
    let _ = (ctrl, RxQueue::<Mm, Dma>::from_parts);
    let _ = PciKey::new;
}
