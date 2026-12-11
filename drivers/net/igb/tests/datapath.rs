//! The data path against the model: advanced data and context
//! descriptors, reclaim, ring exhaustion, receive with every write-back
//! field, multi-buffer frames, drops, filtering and loopback.

mod common;

use common::*;
use igb::ctrl::RxMode;
use igb::rx::{Rx, RxDrop};
use igb::tx::{Offload, Segment, Tso, TxError, TxFlags, TxLimits};
use igb::wire::rx::{RxChecksum, RxStatErr};
use igb::wire::tx::{L4Type, TxCmd, TxContext, TxData, TxDescKind, tx_desc_kind};
use igb::{Invalid, regs};
use igb_model::{Fault, ModelConfig};
use sim::DmaBuffer;

fn desc(tx: &Tx, slot: u32) -> [u8; 16] {
    let mut d = [0u8; 16];
    tx.buffer().read_bytes(slot as usize * 16, &mut d);
    d
}

/// RFC 1071 ones-complement sum of big-endian 16-bit words.
fn ones_sum(data: &[u8], mut acc: u32) -> u16 {
    for c in data.chunks(2) {
        let w = if c.len() == 2 {
            u16::from_be_bytes([c[0], c[1]])
        } else {
            u16::from_be_bytes([c[0], 0])
        };
        acc += u32::from(w);
    }
    while acc > 0xFFFF {
        acc = (acc & 0xFFFF) + (acc >> 16);
    }
    acc as u16
}

/// An IPv4/UDP frame to the peer whose UDP checksum field holds the
/// pseudo-header sum, as the stack leaves it for `CHECKSUM_PARTIAL`.
fn udp_frame(payload: &[u8]) -> Vec<u8> {
    let udp_len = 8 + payload.len();
    let mut ip = vec![
        0x45, 0, 0, 0, 0, 1, 0, 0, 64, 17, 0, 0, 10, 0, 2, 15, 10, 0, 2, 2,
    ];
    let total = (20 + udp_len) as u16;
    ip[2..4].copy_from_slice(&total.to_be_bytes());
    let hc = !ones_sum(&ip, 0);
    ip[10..12].copy_from_slice(&hc.to_be_bytes());
    let mut udp = vec![0x12, 0x34, 0x00, 0x35];
    udp.extend_from_slice(&(udp_len as u16).to_be_bytes());
    let mut pseudo = Vec::new();
    pseudo.extend_from_slice(&ip[12..20]);
    pseudo.extend_from_slice(&[0, 17]);
    pseudo.extend_from_slice(&(udp_len as u16).to_be_bytes());
    udp.extend_from_slice(&ones_sum(&pseudo, 0).to_be_bytes());
    udp.extend_from_slice(payload);
    let mut l3 = ip;
    l3.extend_from_slice(&udp);
    frame(PEER, MAC, 0x0800, &l3)
}

#[test]
fn transmit_one_frame_and_reclaim() {
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    assert_eq!(tx.free(), RING - 1);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(h.count, 1);
    assert_eq!(h.first, h.last);
    assert_eq!(tx.in_flight(), 1);
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("frame on the wire");
    assert_eq!(sent, f);
    assert!(tx.is_done(&sim, &h));
    assert!(tx.reclaim(&sim, &h));
    assert_eq!(tx.in_flight(), 0);
    assert!(!tx.reclaim(&sim, &h), "a handle reclaims once");
    // TXDW landed and decodes as transmit work.
    let ev = irq(&ctrl).take_irq();
    ctrl.on_irq(ev);
    assert!(ev.asserted && ev.tx);
    // The descriptor before write-back carried DEXT|IFCS|EOP|RS and PAYLEN;
    // after it, DD in the upper dword.
    let d = desc(&tx, h.last.0);
    assert_eq!(d[12] & 1, 1, "DD");
    assert_eq!(regs::stats::GPTC, 0x04080);
    assert_eq!(reg(&sim, regs::tdh(0).offset), 1);
}

#[test]
fn descriptors_are_advanced_data_with_paylen() {
    // Hold write-back so the descriptor stays as the driver wrote it.
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let f = test_frame(200);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    let d = desc(&tx, h.last.0);
    assert_eq!(tx_desc_kind(&d), TxDescKind::Data);
    let x = TxData::decode(&d);
    assert_eq!(usize::from(x.len), f.len());
    assert_eq!(x.paylen as usize, f.len());
    for b in [TxCmd::DEXT, TxCmd::IFCS, TxCmd::EOP, TxCmd::RS] {
        assert!(x.cmd.is_set(b), "{b:?}");
    }
    assert!(!x.cmd.is_set(TxCmd::VLE));
    assert!(!tx.is_done(&sim, &h));
    assert!(!tx.reclaim(&sim, &h));
}

#[test]
fn segments_are_chunked_at_the_descriptor_limit() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    tx.set_limits(TxLimits {
        max_per_txd: 1000,
        ctx_idx: None,
    });
    let f = test_frame(2600);
    let mut buf = sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    let a = buf.bus_addr();
    let segs = [Segment::new(a, 1500), Segment::new(a.offset(1500), 1100)];
    let h = tx
        .transmit(&sim, segs.iter().copied(), TxFlags::default())
        .unwrap();
    // 1500 -> 1000 + 500, 1100 -> 1000 + 100.
    assert_eq!(h.count, 4);
    let sent = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(sent, f);
    // PAYLEN only on the first descriptor.
    let first = TxData::decode(&desc(&tx, h.first.0));
    assert_eq!(first.paylen as usize, f.len());
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn vlan_insertion_uses_a_context_descriptor() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let f = test_frame(100);
    let (_b, h) = transmit_with(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            vlan: Some(0x0123),
            ..TxFlags::default()
        },
    );
    assert_eq!(h.count, 2, "context + data");
    let c = desc(&tx, h.first.0);
    assert_eq!(tx_desc_kind(&c), TxDescKind::Context);
    assert_eq!(TxContext::decode(&c).vlan, 0x0123);
    let d = TxData::decode(&desc(&tx, h.last.0));
    assert!(d.cmd.is_set(TxCmd::VLE));
    // Let the engine run: the frame leaves tagged.
    sim.with_device(|m, _| m.clear_faults());
    let mut tx2 = tx;
    tx2.ring_doorbell(&sim);
    sim.tick();
    let sent = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(&sent[12..16], &[0x81, 0x00, 0x01, 0x23]);
    assert_eq!(&sent[16..], &f[12..]);
}

#[test]
fn udp_checksum_offload() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let f = udp_frame(b"hello, igb");
    let (_b, h) = transmit_with(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            offload: Offload::Checksum {
                l3_offset: 14,
                l4_offset: 34,
                l4: L4Type::Udp,
            },
            ..TxFlags::default()
        },
    );
    assert_eq!(h.count, 2);
    let sent = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    // Verify: pseudo header + UDP header + payload sums to 0xFFFF.
    let udp = &sent[34..];
    let mut pseudo = Vec::new();
    pseudo.extend_from_slice(&sent[26..34]);
    pseudo.extend_from_slice(&[0, 17]);
    pseudo.extend_from_slice(&(udp.len() as u16).to_be_bytes());
    let total = ones_sum(udp, u32::from(ones_sum(&pseudo, 0)));
    assert_eq!(total, 0xFFFF, "checksum {:02x?}", &udp[6..8]);
    assert!(tx.reclaim(&sim, &h));
}

#[test]
fn tso_context_carries_mss_and_header_length() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let f = test_frame(4000);
    let (_b, h) = transmit_with(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            offload: Offload::Tso(Tso {
                ipv4: true,
                l3_offset: 14,
                l4_offset: 34,
                hdr_len: 54,
                mss: 1448,
            }),
            ..TxFlags::default()
        },
    );
    let c = TxContext::decode(&desc(&tx, h.first.0));
    assert_eq!((c.mss, c.l4len, c.maclen, c.iplen), (1448, 20, 14, 20));
    assert!(c.ipv4);
    assert_eq!(c.l4, L4Type::Tcp);
    let d = TxData::decode(&desc(&tx, h.first.0 + 1));
    assert!(d.cmd.is_set(TxCmd::TSE));
    assert_eq!(d.paylen as usize, f.len() - 54, "PAYLEN excludes headers");
    sim.with_device(|m, _| m.clear_faults());
    tx.ring_doorbell(&sim);
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.tso_frames), 1);
}

#[test]
fn transmit_rejects_empty_frames() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let buf = sim.alloc(64, 64);
    let r = tx.transmit(
        &sim,
        core::iter::once(Segment::new(buf.bus_addr(), 0)),
        TxFlags::default(),
    );
    assert_eq!(r, Err(TxError::Invalid(Invalid::EmptyFrame)));
    assert_eq!(tx.in_flight(), 0);
}

#[test]
fn tx_ring_full_then_reclaim_in_order() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::TxWritebackWithheld));
    let f = test_frame(60);
    let mut buf = sim.alloc(64, 64);
    buf.write_bytes(0, &f);
    let seg = Segment::new(buf.bus_addr(), f.len() as u32);
    let mut handles = Vec::new();
    loop {
        match tx.transmit(&sim, core::iter::once(seg), TxFlags::default()) {
            Ok(h) => handles.push(h),
            Err(TxError::RingFull { need, free }) => {
                assert_eq!(need, 1 + 3, "count + the three-slot gap");
                assert!(free < need);
                break;
            }
            Err(e) => panic!("{e:?}"),
        }
    }
    assert_eq!(handles.len() as u32, RING - 1 - 3);
    assert!(!tx.should_wake());
    sim.with_device(|m, _| m.clear_faults());
    tx.ring_doorbell(&sim);
    sim.tick();
    // Out of order is refused; in order works.
    assert!(!tx.reclaim(&sim, &handles[1]));
    for h in &handles {
        assert!(tx.reclaim(&sim, h));
    }
    assert!(tx.should_wake());
    assert_eq!(tx.free(), RING - 1);
    assert_eq!(
        sim.with_device(|m, _| m.take_tx_frames()).len(),
        handles.len()
    );
}

#[test]
fn receive_one_frame() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let posted = posted_addrs(&bufs);
    let f = test_frame(200);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &f) else {
        panic!("no frame");
    };
    assert_eq!(fr.slot.0, 0);
    assert_eq!(usize::from(fr.len), f.len(), "SECRC: no FCS");
    assert!(fr.eop && fr.status.is_set(RxStatErr::DD));
    assert_eq!(fr.vlan, None);
    assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
    assert!(rx.receive(&sim).is_none());
    assert_eq!(rx.head().0, 1);
}

#[test]
fn received_udp_checksum_is_verified() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    // A frame to us whose UDP checksum is correct.
    let mut f = udp_frame(b"0123456789");
    f[0..6].copy_from_slice(&MAC);
    f[6..12].copy_from_slice(&PEER);
    let udp_len = f.len() - 34;
    let mut pseudo = Vec::new();
    pseudo.extend_from_slice(&f[26..34]);
    pseudo.extend_from_slice(&[0, 17]);
    pseudo.extend_from_slice(&(udp_len as u16).to_be_bytes());
    f[40] = 0;
    f[41] = 0;
    let s = !ones_sum(&f[34..], u32::from(ones_sum(&pseudo, 0)));
    f[40..42].copy_from_slice(&s.to_be_bytes());
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &f) else {
        panic!()
    };
    assert_eq!(fr.checksum, RxChecksum::Good, "{:?}", fr.status);
    assert!(fr.status.is_set(RxStatErr::UDPCS));
}

#[test]
fn receive_wraps_the_ring() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    for i in 0..(RING * 2 + 5) {
        let f = test_frame(64 + (i as usize % 100));
        let got = inject(&sim, &mut rx, &f).expect("frame");
        let slot = got.slot();
        assert_eq!(slot.0, i % RING);
        // Re-post the same buffer: the ring never runs dry.
        let addr = bufs[(i % (RING - 1)) as usize].bus_addr();
        assert!(rx.post(addr));
        rx.ring_doorbell(&sim);
    }
}

#[test]
fn rx_ring_starvation_counts_missed_packets() {
    let (sim, ctrl, _tx, _rx, _bufs) = live(ModelConfig::default());
    let _ = ctrl;
    // 63 buffers posted: the 64th frame finds no descriptor.
    for _ in 0..RING - 1 {
        assert!(sim.with_device(|m, bus| m.inject_frame(bus, &test_frame(64))));
    }
    let more = sim.with_device(|m, bus| m.inject_frame(bus, &test_frame(64)));
    assert!(!more);
    assert!(reg(&sim, regs::stats::MPC) >= 1 || reg(&sim, regs::stats::RNBC) >= 1);
}

#[test]
fn frames_longer_than_a_buffer_span_descriptors() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let posted = posted_addrs(&bufs);
    let f = test_frame(5000);
    assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
    sim.tick();
    let mut got = Vec::new();
    let mut pieces = 0;
    while let Some(Rx::Frame(fr)) = rx.receive(&sim) {
        pieces += 1;
        got.extend_from_slice(&frame_bytes(&bufs, &posted, &fr));
        if fr.eop {
            break;
        }
        assert_eq!(usize::from(fr.len), BUF);
    }
    assert_eq!(pieces, 3, "2048 + 2048 + 904");
    assert_eq!(got, f);
}

#[test]
fn frame_errors_are_dropped_unless_rx_all() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.inject(Fault::RxErrors(RxStatErr(0).with(RxStatErr::CE, 1).0)));
    match inject(&sim, &mut rx, &test_frame(100)) {
        Some(Rx::Dropped {
            reason: RxDrop::FrameError(se),
            ..
        }) => assert!(se.is_set(RxStatErr::CE)),
        other => panic!("{other:?}"),
    }
    // NETIF_F_RXALL: delivered, errors visible.
    let mut c = config();
    c.rx_all = true;
    let (sim, _ctrl, _tx, mut rx, _bufs) = live_with(ModelConfig::default(), c);
    sim.with_device(|m, _| m.inject(Fault::RxErrors(RxStatErr(0).with(RxStatErr::CE, 1).0)));
    match inject(&sim, &mut rx, &test_frame(100)) {
        Some(Rx::Frame(fr)) => assert!(fr.status.is_set(RxStatErr::CE)),
        other => panic!("{other:?}"),
    }
}

#[test]
fn vlan_tags_are_stripped_and_filtered() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            vlan_strip: true,
            ..RxMode::default()
        },
    )
    .unwrap();
    let mut tagged = test_frame(100);
    tagged.splice(12..12, [0x81, 0x00, 0x00, 0x05]);
    // VFE is on and VLAN 5 is not in the table: dropped by the filter.
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &tagged)));
    ctrl.set_vlan_filter(&sim, 5, true);
    let Some(Rx::Frame(fr)) = inject(&sim, &mut rx, &tagged) else {
        panic!()
    };
    assert_eq!(fr.vlan, Some(5));
    assert!(fr.status.is_set(RxStatErr::VP));
    assert_eq!(usize::from(fr.len), tagged.len() - 4);
}

#[test]
fn unicast_filtering_follows_rar_and_promiscuous_mode() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let other = frame([0x02, 9, 9, 9, 9, 9], PEER, 0x88B5, &[0; 50]);
    assert!(!sim.with_device(|m, bus| m.inject_frame(bus, &other)));
    let bcast = frame([0xff; 6], PEER, 0x0806, &[0; 46]);
    assert!(matches!(inject(&sim, &mut rx, &bcast), Some(Rx::Frame(_))));
    ctrl.set_rx_mode(
        &sim,
        RxMode {
            promiscuous: true,
            ..RxMode::default()
        },
    )
    .unwrap();
    assert!(matches!(inject(&sim, &mut rx, &other), Some(Rx::Frame(_))));
}

#[test]
fn loopback_carries_a_frame_from_tx_to_rx() {
    let (sim, _ctrl, mut tx, mut rx, bufs) = live(ModelConfig {
        loopback: true,
        ..ModelConfig::default()
    });
    let posted = posted_addrs(&bufs);
    let f = test_frame(500);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    sim.tick();
    assert!(tx.reclaim(&sim, &h));
    let Some(Rx::Frame(fr)) = rx.receive(&sim) else {
        panic!()
    };
    assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
}

#[test]
fn ring_construction_is_validated() {
    let (sim, ctrl) = world(ModelConfig::default());
    let ok = sim.alloc(64 * 16, 128);
    assert!(RxQ::new(ok, ctrl.mmio_handle(), 0, 60, ctrl.rx_options()).is_err());
    let small = sim.alloc(32 * 16, 128);
    assert!(
        Tx::new(small, ctrl.mmio_handle(), 0, 64).is_err(),
        "buffer too small"
    );
    let ok = sim.alloc(64 * 16, 128);
    assert!(Tx::new(ok, ctrl.mmio_handle(), 16, 64).is_err());
    let ok = sim.alloc(64 * 16, 128);
    let mut opts = ctrl.rx_options();
    opts.buffer_len = 1500;
    assert!(RxQ::new(ok, ctrl.mmio_handle(), 0, 64, opts).is_err());
}

/// `update_stats` accumulates the clear-on-read counters into 64-bit
/// totals (Linux `igb_update_stats()`), derives the interface counters,
/// and refuses an all-ones block.
#[test]
fn update_stats_accumulates_and_refuses_a_gone_device() {
    let (sim, mut ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(200);
    let _ = transmit(&sim, &mut tx, &f);
    sim.with_device(|m, _| m.take_transmitted())
        .expect("frame on the wire");
    assert!(matches!(inject(&sim, &mut rx, &f), Some(Rx::Frame(_))));
    ctrl.update_stats().expect("statistics");
    let s = *ctrl.stats();
    assert_eq!((s.gprc, s.gptc, s.tpr), (1, 1, 1));
    assert_eq!(s.gorc, f.len() as u64 + 4, "GORC counts the FCS");
    // The counters cleared on read: a second update adds nothing new.
    ctrl.update_stats().expect("statistics");
    assert_eq!(*ctrl.stats(), s);
    assert_eq!(ctrl.stats().net().multicast, s.mprc);
    // Gone: the all-ones block is not added.
    assert!(matches!(inject(&sim, &mut rx, &f), Some(Rx::Frame(_))));
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.update_stats(), Err(igb::Error::Gone));
    assert_eq!(*ctrl.stats(), s);
}
