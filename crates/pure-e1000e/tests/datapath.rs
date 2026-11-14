//! The data path against the model: transmit descriptors of every kind,
//! reclaim, ring exhaustion, receive in both descriptor formats, drops,
//! overrun and interrupt cause decoding.

mod common;

use common::*;
use pure_e1000e::ctrl::Config;
use pure_e1000e::regs::{self, Icr, Rctl};
use pure_e1000e::rx::{Rx, RxDrop, RxFormat, RxQueue};
use pure_e1000e::tx::{Offload, Segment, Tso, TxError, TxFlags, TxLimits};
use pure_e1000e::wire::rx::{RxChecksum, RxErrors};
use pure_e1000e::wire::tx::{TxDescKind, TxStatus, tx_desc_kind};
use pure_e1000e_model::{Fault, ModelConfig};
use pure_sim::{BusAddr, DmaBuffer};

fn posted_addrs(bufs: &[Dma]) -> Vec<BusAddr> {
    bufs.iter().map(DmaBuffer::bus_addr).collect()
}

#[test]
fn transmit_one_frame_and_reclaim() {
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(300);
    assert_eq!(tx.free(), RING - 1);
    let (_buf, h) = transmit(&sim, &mut tx, &f);
    assert_eq!(h.count, 1);
    assert_eq!(tx.in_flight(), 1);
    // The model consumed it at the TDT write.
    let sent = sim
        .with_device(|m, _| m.take_transmitted())
        .expect("frame on the wire");
    assert_eq!(sent, f);
    let st = tx.reclaim(&sim, &h).expect("DD");
    assert!(st.is_set(TxStatus::DD));
    assert_eq!(tx.in_flight(), 0);
    assert!(tx.reclaim(&sim, &h).is_none(), "a handle reclaims once");
    // TXDW landed and decodes as transmit work.
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.tx);
    // The last descriptor carries EOP|IFCS|RS|IDE (TxIntDelay != 0).
    let mut d = [0u8; 16];
    tx.buffer().read_bytes(h.last.offset(16), &mut d);
    assert_eq!(tx_desc_kind(&d), TxDescKind::Legacy);
    assert_eq!(d[11] & 0x8B, 0x8B);
}

#[test]
fn transmit_segments_are_chunked_at_the_fifo_limit() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let limit = 200;
    tx.set_limits(TxLimits {
        max_per_txd: limit,
        ..TxLimits::default()
    });
    let f = test_frame(1000);
    let mut a = sim.alloc(600, 64);
    let mut b = sim.alloc(400, 64);
    a.write_bytes(0, &f[..600]);
    b.write_bytes(0, &f[600..]);
    let segs = [
        Segment::new(a.bus_addr(), 600),
        Segment::new(b.bus_addr(), 400),
    ];
    // e1000_xmit_frame() counts one extra ("count++" for the head) on top
    // of the per-segment ceilings: a conservative 6 for the 5 used.
    assert_eq!(
        tx.descriptors_needed(segs.iter().copied(), Offload::None),
        1 + 3 + 2
    );
    let h = tx
        .transmit(&sim, segs.iter().copied(), TxFlags::default())
        .unwrap();
    assert_eq!(h.count, 5);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(f.as_slice())
    );
    assert!(tx.reclaim(&sim, &h).is_some());
}

#[test]
fn transmit_with_checksum_and_tso_contexts() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(200);
    let mut buf = sim.alloc(f.len(), 64);
    buf.write_bytes(0, &f);
    let seg = core::iter::once(Segment::new(buf.bus_addr(), f.len() as u32));
    let csum = TxFlags {
        offload: Offload::Checksum {
            start: 34,
            offset: 16,
            tcp: true,
        },
        vlan: Some(0x123),
        ..TxFlags::default()
    };
    let h = tx.transmit(&sim, seg.clone(), csum).unwrap();
    assert_eq!(h.count, 2, "context + data");
    let mut d = [0u8; 16];
    tx.buffer().read_bytes(h.first.offset(16), &mut d);
    assert_eq!(tx_desc_kind(&d), TxDescKind::Context);
    tx.buffer().read_bytes(h.last.offset(16), &mut d);
    assert_eq!(tx_desc_kind(&d), TxDescKind::Data);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(f.as_slice())
    );
    assert!(tx.reclaim(&sim, &h).is_some());

    let tso = TxFlags {
        offload: Offload::Tso(Tso {
            ipv4: true,
            ip_start: 14,
            ip_csum_offset: 24,
            tcp_start: 34,
            tcp_csum_offset: 50,
            hdr_len: 54,
            mss: 1460,
        }),
        ..TxFlags::default()
    };
    let h = tx.transmit(&sim, seg, tso).unwrap();
    assert_eq!(h.count, 2);
    assert_eq!(
        sim.with_device(|m, _| m.take_transmitted()).as_deref(),
        Some(f.as_slice())
    );
    assert!(tx.reclaim(&sim, &h).is_some());
}

#[test]
fn transmit_rejects_empty_segments() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    let r = tx.transmit(
        &sim,
        core::iter::once(Segment::new(BusAddr(0x1000), 0)),
        TxFlags::default(),
    );
    assert!(matches!(r, Err(TxError::Invalid(_))));
    let r = tx.transmit(&sim, core::iter::empty(), TxFlags::default());
    assert!(matches!(r, Err(TxError::Invalid(_))));
    assert_eq!(tx.in_flight(), 0);
}

#[test]
fn tx_ring_full_then_reclaim_in_order() {
    let (sim, _ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    // Hold the transmitter so nothing completes.
    sim.with_device(|m, _| {
        let t = m.reg(regs::TCTL.offset);
        m.set_reg(
            regs::TCTL.offset,
            t & !regs::Tctl(0).with(regs::Tctl::EN, 1).0,
        );
    });
    let f = test_frame(64);
    let mut handles = Vec::new();
    let mut bufs = Vec::new();
    loop {
        let mut buf = sim.alloc(64, 64);
        buf.write_bytes(0, &f);
        match tx.enqueue(
            core::iter::once(Segment::new(buf.bus_addr(), 64)),
            TxFlags::default(),
        ) {
            Ok(h) => {
                handles.push(h);
                bufs.push(buf);
            }
            Err(TxError::RingFull { need, free }) => {
                // 1 (head) + 1 (the segment) + the 2-descriptor gap.
                assert_eq!(need, 4);
                assert!(free < 4);
                break;
            }
            Err(e) => panic!("{e:?}"),
        }
    }
    // size-1 usable, stopping when fewer than 4 remain: 3 left unused.
    assert_eq!(handles.len() as u32, RING - 1 - 3);
    assert!(!tx.should_wake());
    assert!(tx.needs_doorbell());
    tx.ring_doorbell(&sim).unwrap();
    assert!(!tx.needs_doorbell());
    // Nothing is done while TCTL.EN is clear.
    assert!(tx.reclaim(&sim, &handles[0]).is_none());
    // Release the transmitter: the model drains TDH..TDT.
    sim.with_device(|m, _| {
        let t = m.reg(regs::TCTL.offset);
        m.set_reg(
            regs::TCTL.offset,
            t | regs::Tctl(0).with(regs::Tctl::EN, 1).0,
        );
    });
    sim.tick();
    assert_eq!(sim.with_device(|m, _| m.transmitted().len()), handles.len());
    // Out of order reclaim is refused even though DD is set.
    assert!(tx.is_done(&sim, &handles[1]));
    assert!(tx.reclaim(&sim, &handles[1]).is_none());
    for h in &handles {
        assert!(tx.reclaim(&sim, h).is_some());
    }
    assert!(tx.should_wake());
    assert_eq!(tx.free(), RING - 1);
    // The next transmits continue from slot 60 and wrap to 0.
    for want in [60, 61, 62, 63, 0, 1] {
        let (_b, h) = transmit(&sim, &mut tx, &f);
        assert_eq!(h.first.0, want, "{h:?}");
        assert!(tx.reclaim(&sim, &h).is_some());
    }
}

#[test]
fn receive_one_frame_extended() {
    let (sim, mut ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let posted = posted_addrs(&bufs);
    let f = test_frame(600);
    assert!(!rx.has_pending());
    let got = inject(&sim, &mut rx, &f).expect("a descriptor");
    let Rx::Frame(fr) = got else {
        panic!("{got:?}")
    };
    assert_eq!(fr.slot.0, 0);
    assert_eq!(usize::from(fr.len), f.len(), "CRC stripped by the MAC");
    assert_eq!(fr.vlan, None);
    assert_eq!(fr.checksum, RxChecksum::None);
    assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
    assert_eq!(rx.posted(), RING - 2);
    // Re-post the buffer and ring the tail.
    assert!(rx.post(posted[fr.slot.0 as usize]));
    assert!(rx.needs_doorbell());
    rx.ring_doorbell(&sim).unwrap();
    assert_eq!(rx.posted(), RING - 1);
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.rx && !ev.rx_overrun);
}

#[test]
fn receive_wraps_the_ring() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let mut posted = posted_addrs(&bufs);
    posted.push(BusAddr(0)); // slot RING-1 is the gap at first
    for i in 0..(3 * RING as usize) {
        let f = test_frame(60 + (i % 1400));
        let got = inject(&sim, &mut rx, &f).expect("frame");
        let Rx::Frame(fr) = got else {
            panic!("{got:?}")
        };
        assert_eq!(fr.slot.0 as usize, i % RING as usize);
        assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
        // Re-post the same buffer at the tail.
        let addr = posted[fr.slot.0 as usize];
        let tail = rx.tail();
        assert!(rx.post(addr));
        posted[tail.0 as usize] = addr;
        rx.ring_doorbell(&sim).unwrap();
    }
    assert!(rx.receive(&sim).is_none());
}

#[test]
fn rx_ring_overrun_is_reported() {
    let (sim, mut ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    let f = test_frame(100);
    // Fill every posted buffer without re-posting.
    for _ in 0..RING - 1 {
        assert!(sim.with_device(|m, bus| m.inject_frame(bus, &f)));
    }
    assert!(
        !sim.with_device(|m, bus| m.inject_frame(bus, &f)),
        "no descriptor left"
    );
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.rx && ev.rx_overrun);
    assert_eq!(sim.with_device(|m, _| m.reg(regs::stats::RNBC)), 1);
    let mut n = 0;
    while let Some(Rx::Frame(_)) = rx.receive(&sim) {
        n += 1;
    }
    assert_eq!(n, RING - 1);
    assert_eq!(rx.posted(), 0);
}

#[test]
fn rx_frame_errors_are_dropped_unless_rx_all() {
    let (sim, _ctrl, _tx, mut rx, bufs) = live(ModelConfig::default());
    let f = test_frame(120);
    let ce = RxErrors(0).with(RxErrors::CE, 1).0;
    sim.with_device(|m, _| m.inject(Fault::RxErrors(ce)));
    let got = inject(&sim, &mut rx, &f).unwrap();
    assert_eq!(
        got,
        Rx::Dropped {
            slot: pure_hw::Slot(0),
            reason: RxDrop::FrameError(RxErrors(ce))
        }
    );
    // A checksum error is not a frame error: delivered with a Bad verdict.
    let tcpe = RxErrors(0).with(RxErrors::TCPE, 1).0;
    sim.with_device(|m, _| m.inject(Fault::RxErrors(tcpe)));
    let got = inject(&sim, &mut rx, &f).unwrap();
    let Rx::Frame(fr) = got else {
        panic!("{got:?}")
    };
    assert_eq!(fr.errors, RxErrors(tcpe));
    // Opt in to bad frames.
    let mut o = rx.options();
    o.accept_errors = true;
    rx.set_options(o);
    sim.with_device(|m, _| m.inject(Fault::RxErrors(ce)));
    let got = inject(&sim, &mut rx, &f).unwrap();
    assert!(matches!(got, Rx::Frame(fr) if fr.errors == RxErrors(ce) && fr.slot.0 == 2));
    drop(bufs);
}

#[test]
fn oversized_frame_fragments_are_discarded() {
    let (sim, _ctrl, _tx, mut rx, _bufs) = live(ModelConfig::default());
    // 2048-byte buffers, 3000-byte frame: two descriptors, neither usable.
    let f = test_frame(3000);
    let first = inject(&sim, &mut rx, &f).unwrap();
    assert_eq!(
        first,
        Rx::Dropped {
            slot: pure_hw::Slot(0),
            reason: RxDrop::Fragment
        }
    );
    assert!(rx.is_discarding());
    let second = rx.receive(&sim).unwrap();
    assert_eq!(second.slot().0, 1);
    assert!(matches!(
        second,
        Rx::Dropped {
            reason: RxDrop::Fragment,
            ..
        }
    ));
    assert!(!rx.is_discarding());
    // The next good frame is delivered.
    let g = test_frame(100);
    assert!(matches!(inject(&sim, &mut rx, &g), Some(Rx::Frame(fr)) if fr.slot.0 == 2));
}

#[test]
fn legacy_descriptors_without_crc_stripping() {
    let mut config = Config::for_pci(QEMU_ID).unwrap();
    config.rx_format = RxFormat::Legacy;
    config.crc_stripping = false;
    let (sim, mut ctrl) = world_with(ModelConfig::default(), &config);
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, RING as usize - 1);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert_eq!(rx.options().format, RxFormat::Legacy);
    assert!(!rx.options().crc_stripped);
    sim.with_device(|m, _| {
        assert!(!regs::Rfctl(m.reg(regs::RFCTL.offset)).is_set(regs::Rfctl::EXTEN));
        assert!(!Rctl(m.reg(regs::RCTL.offset)).is_set(Rctl::SECRC));
    });
    wait_link(&sim, &mut ctrl).unwrap();
    let f = test_frame(500);
    let got = inject(&sim, &mut rx, &f).unwrap();
    let Rx::Frame(fr) = got else {
        panic!("{got:?}")
    };
    // The MAC delivered frame + FCS; the ring reports the frame length.
    assert_eq!(usize::from(fr.len), f.len());
    let posted = posted_addrs(&bufs);
    assert_eq!(frame_bytes(&bufs, &posted, &fr), f);
    let mut with_fcs = vec![0u8; f.len() + 4];
    bufs[0].read_bytes(0, &mut with_fcs);
    let crc = !pure_e1000e::ich8lan::ether_crc_le(&f);
    assert_eq!(&with_fcs[f.len()..], &crc.to_le_bytes());
}

#[test]
fn rx_buffer_sizes_round_trip_through_rctl() {
    use pure_e1000e::rx::RxBufferSize;
    for (bytes, sz) in [
        (256, RxBufferSize::B256),
        (512, RxBufferSize::B512),
        (1024, RxBufferSize::B1024),
        (2048, RxBufferSize::B2048),
        (4096, RxBufferSize::B4096),
        (8192, RxBufferSize::B8192),
        (16384, RxBufferSize::B16384),
    ] {
        assert_eq!(RxBufferSize::from_bytes(bytes), Some(sz));
        assert_eq!(sz.bytes(), bytes);
        let (bsize, bsex) = sz.rctl_encoding();
        let rctl = Rctl(0).with(Rctl::BSIZE, bsize).with(Rctl::BSEX, bsex);
        assert_eq!(RxBufferSize::from_rctl(rctl), sz);
    }
    assert_eq!(RxBufferSize::from_bytes(1500), None);
}

#[test]
fn ring_construction_is_validated() {
    let (sim, ctrl) = world(ModelConfig::default());
    let small = sim.alloc(16 * 8, 4096);
    assert!(RxQueue::<S>::new(small, ctrl.mmio_handle(), 0, 64, ctrl.rx_options()).is_err());
    let odd = sim.alloc(4096, 4096);
    assert!(RxQueue::<S>::new(odd, ctrl.mmio_handle(), 0, 100, ctrl.rx_options()).is_err());
    let q2 = sim.alloc(4096, 4096);
    assert!(RxQueue::<S>::new(q2, ctrl.mmio_handle(), 2, 64, ctrl.rx_options()).is_err());
    let ok = sim.alloc(4096, 4096);
    assert!(RxQueue::<S>::new(ok, ctrl.mmio_handle(), 1, 64, ctrl.rx_options()).is_ok());
}

#[test]
fn icr_decoding_and_rearm() {
    let (sim, mut ctrl, mut tx, mut rx, _bufs) = live(ModelConfig::default());
    // Drain whatever bring-up left.
    let _ = ctrl.handle_icr(&sim);
    assert!(!sim.irq_asserted());
    let f = test_frame(80);
    let (_b, h) = transmit(&sim, &mut tx, &f);
    assert!(sim.irq_asserted());
    assert_eq!(sim.with_device(|m, _| m.asserted_vectors()), vec![1]);
    // The message goes out: EIAC clears TXQ0 in ICR, EIAME masks it in IMS
    // (e1000_intr_msix_tx does not read ICR at all).
    sim.with_device(|m, _| m.deliver_vector());
    assert!(!sim.irq_asserted());
    assert!(!Icr(sim.with_device(|m, _| m.reg(regs::IMS.offset))).is_set(Icr::TXQ0));
    tx.reclaim(&sim, &h).unwrap();
    // TXDW is still latched for a legacy-style reader.
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.tx && !ev.rx && !ev.link_change);
    // e1000_intr_msix_tx: ew32(IMS, tx_ring->ims_val).
    ctrl.rearm_queue(&sim, Icr(0).with(Icr::TXQ0, 1).with(Icr::RXQ0, 1));
    assert!(Icr(sim.with_device(|m, _| m.reg(regs::IMS.offset))).is_set(Icr::TXQ0));
    assert!(inject(&sim, &mut rx, &f).is_some());
    assert_eq!(sim.with_device(|m, _| m.asserted_vectors()), vec![0]);
    sim.with_device(|m, _| m.deliver_vector());
    let ev = ctrl.handle_icr(&sim);
    assert!(ev.rx && !ev.tx);
    ctrl.poke_rx(&sim);
    assert!(ctrl.handle_icr(&sim).rx);
}
