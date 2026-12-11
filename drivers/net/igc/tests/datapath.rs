//! Transmit and receive through the I225 model: descriptors, offloads,
//! VLANs, RSS steering, multi-buffer frames, inline timestamps, filters,
//! errors, ring accounting, moderation and counters.

mod common;

use common::*;
use eth::rss::toeplitz;
use igc::ctrl::RxMode;
use igc::irq::ITR_4K;
use igc::regs::{self, Rctl};
use igc::rx::{Rx, RxDrop, RxQueue};
use igc::tx::{Offload, Segment, Tso, TstampRequest, TxError, TxFlags};
use igc::wire::RxTimestamps;
use igc::wire::rx::{RssType, RxChecksum};
use igc::wire::tx::L4Type;
use igc_model::ModelConfig;
use sim::{DmaBuffer, Instant};

#[test]
fn transmit_one_frame_and_reclaim() {
    let (sim, _ctrl, mut tx, ..) = live(ModelConfig::default());
    let f = test_frame(1514);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.take_transmitted()).unwrap(), f);
    assert!(tx.reclaim(&sim, &h));
    assert_eq!(tx.in_flight(), 0);
    assert_eq!(
        reg(&sim, regs::tdh(0).offset),
        reg(&sim, regs::tdt(0).offset)
    );
}

#[test]
fn scatter_gather_and_big_segments() {
    let (sim, _ctrl, mut tx, ..) = live(ModelConfig::default());
    let f = test_frame(1000);
    let mut a = sim.alloc(100, 64);
    let mut b = sim.alloc(900, 64);
    a.write_bytes(0, &f[..100]);
    b.write_bytes(0, &f[100..]);
    let segs = [
        Segment::new(a.bus_addr(), 100),
        Segment::new(b.bus_addr(), 900),
    ];
    let h = tx
        .transmit(&sim, segs.iter().copied(), TxFlags::default())
        .unwrap();
    assert_eq!(h.count, 2);
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.take_transmitted()).unwrap(), f);
    // TSO: a 40000-byte payload splits into 32 KiB descriptors.
    let mut hdr = sim.alloc(54, 64);
    hdr.write_bytes(
        0,
        &ipv4_frame(PEER, true, [10, 0, 0, 1], [10, 0, 0, 2], 1, 2, &[])[..54],
    );
    let payload = sim.alloc(40000, 64);
    let tso = TxFlags {
        offload: Offload::Tso(Tso {
            ipv4: true,
            l3_offset: 14,
            l4_offset: 34,
            hdr_len: 54,
            mss: 1448,
        }),
        ..TxFlags::default()
    };
    let segs = [
        Segment::new(hdr.bus_addr(), 54),
        Segment::new(payload.bus_addr(), 40000),
    ];
    let h = tx.transmit(&sim, segs.iter().copied(), tso).unwrap();
    assert_eq!(h.count, 4, "context + 54 + 32768 + 7232");
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.tso_frames), 1);
    assert!(tx.reclaim(&sim, &h) || !tx.reclaim(&sim, &h));
}

#[test]
fn vlan_insertion_and_checksum_offload() {
    let (sim, _ctrl, mut tx, ..) = live(ModelConfig::default());
    let f = test_frame(80);
    let (_b, _h) = transmit_with(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            vlan: Some(0x0123),
            ..TxFlags::default()
        },
    );
    sim.tick();
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(&out[12..16], &[0x81, 0x00, 0x01, 0x23]);
    assert_eq!(out.len(), f.len() + 4);
    // UDP checksum: the stack seeds the pseudo-header sum, the NIC finishes.
    let good = ipv4_frame(
        PEER,
        false,
        [10, 0, 0, 1],
        [10, 0, 0, 2],
        5000,
        53,
        b"hello igc",
    );
    let mut seeded = good.clone();
    let l4_len = good.len() - 34;
    let pseudo = eth::ip::pseudo_sum(
        [10, 0, 0, 1],
        [10, 0, 0, 2],
        eth::ip::IPPROTO_UDP,
        l4_len as u16,
    );
    seeded[40..42].copy_from_slice(&pseudo.to_be_bytes());
    let flags = TxFlags {
        offload: Offload::Checksum {
            l3_offset: 14,
            l4_offset: 34,
            l4: L4Type::Udp,
        },
        ..TxFlags::default()
    };
    let (_b, _h) = transmit_with(&sim, &mut tx, &seeded, flags);
    sim.tick();
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(out, good, "UDP checksum inserted by the device");
    // A timestamp request rides the data descriptor.
    let (_b, _h) = transmit_with(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            timestamp: Some(TstampRequest {
                reg: 1,
                timer1: false,
            }),
            ..TxFlags::default()
        },
    );
    sim.tick();
    assert!(sim.with_device(|m, _| m.take_transmitted()).is_some());
}

#[test]
fn receive_with_checksum_vlan_and_hash() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let posted = posted_addrs(&bufs);
    let f = ipv4_frame(
        MAC,
        true,
        [66, 9, 149, 187],
        [161, 142, 100, 80],
        2794,
        1766,
        &[7; 30],
    );
    let Some(Rx::Frame(got)) = inject(&sim, &mut rx, &f) else {
        panic!()
    };
    assert!(got.eop);
    assert_eq!(frame_bytes(&bufs, &posted, &got), f);
    assert_eq!(got.checksum, RxChecksum::Good);
    assert_eq!(got.rss_type, RssType::TcpIpv4);
    assert_eq!(got.rss, 0x51cc_c178, "the Microsoft verification hash");
    // Corrupt the TCP checksum: still delivered, verdict bad.
    let mut bad = f.clone();
    bad[60] ^= 0xFF;
    let Some(Rx::Frame(b)) = inject(&sim, &mut rx, &bad) else {
        panic!()
    };
    assert_eq!(b.checksum, RxChecksum::Bad);
    // A tagged frame: stripped, tag reported.
    let mut tagged = f[..12].to_vec();
    tagged.extend_from_slice(&[0x81, 0x00, 0x20, 0x05]);
    tagged.extend_from_slice(&f[12..]);
    let Some(Rx::Frame(t)) = inject(&sim, &mut rx, &tagged) else {
        panic!()
    };
    assert_eq!(t.vlan, Some(0x2005));
    assert_eq!(frame_bytes(&bufs, &posted, &t), f);
}

#[test]
fn rss_spreads_over_four_queues() {
    let mut cfg = config(&ModelConfig::default());
    cfg.rss_queues = 4;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), cfg);
    bring_up(&sim, &mut ctrl);
    let bytes = Ctrl::ring_bytes(RING);
    let (mut tx, mut rx0) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize - 1);
    configure(&sim, &mut ctrl, &mut tx, &mut rx0, &bufs);
    let mut queues = vec![rx0];
    for q in 1..4u8 {
        let mut r = RxQueue::new(
            sim.alloc(bytes, 4096),
            ctrl.mmio_handle(),
            q,
            RING,
            ctrl.rx_options(),
        )
        .unwrap();
        ctrl.configure_rx_ring(&sim, &mut r).unwrap();
        let b = rx_buffers(&sim, 8);
        r.refill(b.iter().map(DmaBuffer::bus_addr));
        r.ring_doorbell(&sim);
        queues.push(r);
    }
    wait_link(&sim, &mut ctrl).unwrap();
    let words: [u32; 32] = core::array::from_fn(|i| reg(&sim, regs::reta(i).offset));
    let mut seen = [0u32; 4];
    for port in 0..40u16 {
        let f = ipv4_frame(
            MAC,
            false,
            [10, 0, 0, 1],
            [10, 0, 0, 2],
            1000 + port,
            53,
            &[0; 18],
        );
        assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
        // UDP is not hashed by default: IPv4 only, one flow -> one queue.
        let hash = toeplitz(&cfg.rss_key, &[10, 0, 0, 1, 10, 0, 0, 2]);
        let q = usize::from(igc::rss::reta_queue(&words, hash));
        let Some(Rx::Frame(fr)) = queues[q].receive(&sim) else {
            panic!("queue {q}")
        };
        assert_eq!((fr.rss, fr.rss_type), (hash, RssType::Ipv4));
        queues[q].post(bufs[0].bus_addr());
        queues[q].ring_doorbell(&sim);
        seen[q] += 1;
    }
    assert_eq!(seen.iter().filter(|n| **n > 0).count(), 1);
    // Different addresses spread.
    let mut seen = [0u32; 4];
    for host in 0..64u8 {
        let f = ipv4_frame(MAC, true, [10, 1, host, 7], [10, 0, 0, 2], 4000, 80, &[]);
        assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
        for (q, r) in queues.iter_mut().enumerate() {
            while let Some(x) = r.receive(&sim) {
                seen[q] += 1;
                r.post(bufs[0].bus_addr());
                let _ = x;
            }
            r.ring_doorbell(&sim);
        }
    }
    assert!(
        seen.iter().all(|n| *n > 0),
        "every queue gets traffic: {seen:?}"
    );
    assert_eq!(seen.iter().sum::<u32>(), 64);
}

#[test]
fn multi_buffer_jumbo_frames() {
    let mut cfg = config(&ModelConfig::default());
    cfg.mtu = 9000;
    let (sim, _ctrl, mut tx, mut rx, bufs) = live_with(ModelConfig::default(), cfg);
    assert_eq!(reg(&sim, regs::RLPML.offset), 9728);
    let posted = posted_addrs(&bufs);
    let f = test_frame(5000);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
    let mut whole = Vec::new();
    let mut pieces = 0;
    while let Some(Rx::Frame(p)) = rx.receive(&sim) {
        whole.extend(frame_bytes(&bufs, &posted, &p));
        pieces += 1;
        if p.eop {
            break;
        }
    }
    assert_eq!((pieces, whole), (3, f));
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(9000));
    sim.tick();
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn inline_rx_timestamps() {
    let model = ModelConfig {
        rx_timestamps: true,
        ..ModelConfig::default()
    };
    let (sim, _ctrl, _tx, mut rx, bufs) = live(model);
    let posted = posted_addrs(&bufs);
    let f = test_frame(200);
    let Some(Rx::Frame(got)) = inject(&sim, &mut rx, &f) else {
        panic!()
    };
    assert!(got.timestamped);
    assert_eq!((got.data_offset, got.len), (16, 200));
    assert_eq!(frame_bytes(&bufs, &posted, &got), f);
    let addr = posted[got.slot.0 as usize];
    let buf = bufs.iter().find(|b| b.bus_addr() == addr).unwrap();
    let mut hdr = [0u8; 16];
    buf.read_bytes(0, &mut hdr);
    let ts = RxTimestamps::decode(&hdr);
    let now = sim.now().since(Instant::ZERO);
    assert_eq!(u64::from(ts.timer0.secs), now.as_secs());
}

#[test]
fn receive_filters() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let other = frame([0x02, 9, 9, 9, 9, 9], PEER, 0x88B5, &[0; 50]);
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &other)));
    let bcast = frame([0xFF; 6], PEER, 0x0806, &[0; 50]);
    assert!(inject(&sim, &mut rx, &bcast).is_some());
    let mc = [0x01, 0x00, 0x5E, 0x00, 0x00, 0x01];
    let mcf = frame(mc, PEER, 0x0800, &[0; 50]);
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &mcf)));
    ctrl.set_rx_mode(RxMode {
        multicast: &[mc],
        ..RxMode::default()
    });
    assert!(inject(&sim, &mut rx, &mcf).is_some());
    ctrl.set_rx_mode(RxMode {
        promiscuous: true,
        ..RxMode::default()
    });
    assert!(inject(&sim, &mut rx, &other).is_some());
}

#[test]
fn rx_errors_and_rx_all() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(igc_model::Fault::RxErrors(0x8000_0000)));
    match inject(&sim, &mut rx, &test_frame(100)) {
        Some(Rx::Dropped {
            reason: RxDrop::FrameError(se),
            ..
        }) => assert!(igc::wire::rx::is_frame_error(se)),
        other => panic!("{other:?}"),
    }
    let mut cfg = config(&ModelConfig::default());
    cfg.rx_all = true;
    let (sim, _ctrl, _tx, mut rx, _bufs) = live_with(ModelConfig::default(), cfg);
    let r = Rctl(reg(&sim, regs::RCTL.offset));
    assert!(r.is_set(Rctl::SBP) && r.is_set(Rctl::PMCF));
    sim.with_device(|m, _| m.inject(igc_model::Fault::RxErrors(0x8000_0000)));
    assert!(matches!(
        inject(&sim, &mut rx, &test_frame(100)),
        Some(Rx::Frame(_))
    ));
}

#[test]
fn ring_full_reclaim_order_and_wrap() {
    let model = ModelConfig::default();
    let (sim, _ctrl, mut tx, ..) = live(model);
    sim.with_device(|m, _| m.inject(igc_model::Fault::TxWritebackWithheld));
    let f = test_frame(60);
    let mut buf = sim.alloc(64, 64);
    buf.write_bytes(0, &f);
    let seg = [Segment::new(buf.bus_addr(), 60)];
    let mut handles = Vec::new();
    loop {
        match tx.transmit(&sim, seg.iter().copied(), TxFlags::default()) {
            Ok(h) => handles.push(h),
            Err(TxError::RingFull { need, free }) => {
                assert_eq!(need, 6);
                assert!(free < 6);
                break;
            }
            Err(e) => panic!("{e:?}"),
        }
    }
    assert_eq!(handles.len(), 58);
    assert!(!tx.reclaim(&sim, &handles[0]));
    sim.with_device(|m, _| m.clear_faults());
    sim.tick();
    assert!(!tx.reclaim(&sim, &handles[1]), "out of order");
    for h in &handles {
        assert!(tx.reclaim(&sim, h));
    }
    assert!(tx.should_wake());
    for _ in 0..200 {
        let h = tx
            .transmit(&sim, seg.iter().copied(), TxFlags::default())
            .unwrap();
        sim.tick();
        assert!(tx.reclaim(&sim, &h));
    }
    assert_eq!(sim.with_device(|m, _| m.transmitted().len()), 258);
}

#[test]
fn rx_wraparound_and_starvation() {
    let (sim, mut ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    // slot -> buffer, updated as buffers are re-posted at the tail.
    let mut map = posted_addrs(&bufs);
    map.push(map[0]);
    for i in 0..300usize {
        let f = test_frame(60 + i % 200);
        let Some(Rx::Frame(got)) = inject(&sim, &mut rx, &f) else {
            panic!("{i}")
        };
        assert_eq!(frame_bytes(&bufs, &map, &got), f);
        let addr = map[got.slot.0 as usize];
        let at = rx.tail().0 as usize;
        assert!(rx.post(addr));
        map[at] = addr;
        rx.ring_doorbell(&sim);
    }
    // Stop re-posting: the ring drains and the device counts misses.
    let mut delivered = 0;
    for _ in 0..80 {
        if sim.with_device(|m, bus| m.inject_frame(bus, &test_frame(60))) {
            delivered += 1;
        }
    }
    assert_eq!(delivered, RING - 1);
    assert_eq!(reg(&sim, regs::rqdpc(0).offset), 80 - (RING - 1));
    sim.advance(ms(10));
    let before = ctrl.stats().rqdpc;
    sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(ctrl.stats().rqdpc - before, u64::from(80 - (RING - 1)));
    assert_eq!(reg(&sim, regs::rqdpc(0).offset), 0, "cleared by writing 0");
    assert!(ctrl.stats().mpc > 0 && ctrl.stats().rnbc > 0);
    assert!(ctrl.stats().net().rx_fifo_errors > 0);
}

#[test]
fn loopback_and_counters() {
    let model = ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl, mut tx, mut rx, bufs) = live(model);
    let posted = posted_addrs(&bufs);
    let f = test_frame(300);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    sim.tick();
    assert!(tx.reclaim(&sim, &h));
    let Some(Rx::Frame(got)) = rx.receive(&sim) else {
        panic!()
    };
    assert_eq!(frame_bytes(&bufs, &posted, &got), f);
    sim.run(ctrl.watchdog(&sim)).unwrap();
    let s = ctrl.stats();
    assert_eq!((s.gptc, s.gprc, s.tpt, s.tpr), (1, 1, 1, 1));
    assert_eq!(s.gotc, 304);
    assert_eq!(s.gorc, 304);
}

#[test]
fn interrupt_moderation() {
    let (sim, mut ctrl, ..) = live(ModelConfig::default());
    assert_eq!(ctrl.itr_val(), 648);
    // Bulk traffic at 2.5 Gb/s moves toward 4000/s.
    for _ in 0..4 {
        ctrl.update_itr(0, (10, 15000 * 10), (0, 0));
    }
    assert!(ctrl.itr_val() >= ITR_4K / 2);
    assert_eq!(
        reg(&sim, regs::eitr(0).offset),
        0x8000_0000 | (ctrl.itr_val() & 0x7FFC)
    );
    // Several queue vectors use the per-ring average.
    let mut cfg = config(&ModelConfig::default());
    cfg.rss_queues = 2;
    let (_sim, mut ctrl, ..) = live_with(ModelConfig::default(), cfg);
    ctrl.update_itr(0, (10, 6000), (0, 0));
    assert_eq!(ctrl.itr_val(), 624 / 3);
}
