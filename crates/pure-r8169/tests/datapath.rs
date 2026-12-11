//! Transmit and receive against the model: single and scattered frames,
//! ring wrap, reclaim order, offload encodings, VLAN stripping, checksum
//! verdicts, error frames, ring exhaustion and interrupt events.

#![allow(clippy::decimal_bitwise_operands, clippy::many_single_char_names)]

mod common;

use common::*;
use proptest::prelude::*;
use pure_r8169::rx::RxOptions;
use pure_r8169::tx::{Segment, TxError};
use pure_r8169::wire::rx::RxChecksum;
use pure_r8169::wire::tx::{L3, L4, TX_VLAN_TAG, v1, v2};
use pure_r8169::wire::{RxVerdict, TxOffload, TxOpts};
use pure_r8169_model::{Chip, Fault};
use pure_sim::DmaBuffer;

const CHIPS: [Chip; 3] = [Chip::Rtl8168h, Chip::Rtl8125b, Chip::Rtl8169sc];

#[test]
fn transmit_reaches_the_wire_and_is_reclaimed() {
    for chip in CHIPS {
        let mut l = live(model(chip));
        let f = test_frame(1514);
        let (_buf, h) = l.transmit(&f, TxOpts::default());
        assert_eq!(h.count, 1);
        l.sim.tick();
        let sent = l
            .sim
            .with_device(|m, _| m.take_transmitted())
            .expect("sent");
        assert_eq!(sent.bytes, f, "{chip:?}");
        assert_eq!(sent.descriptors, 1);
        assert!(l.tx.reclaim(&l.sim, &h));
        assert_eq!(l.tx.in_flight(), 0);
        let ev = l.ctrl.handle_irq(&l.sim).unwrap();
        assert!(ev.ours && ev.tx, "{chip:?}: TxOK");
        l.ctrl.irq_enable(&l.sim);
    }
}

#[test]
fn scattered_frame_and_offload_bits() {
    let mut l = live(model(Chip::Rtl8168h));
    let f = test_frame(600);
    let mut a = l.sim.alloc(100, 64);
    let mut b = l.sim.alloc(500, 64);
    a.write_bytes(0, &f[..100]);
    b.write_bytes(0, &f[100..]);
    let segs = [
        Segment::new(a.bus_addr(), 100),
        Segment::new(b.bus_addr(), 500),
    ];
    let opts = l
        .ctrl
        .tx_opts(
            TxOffload::Checksum {
                l3: L3::Ipv4,
                l4: L4::Tcp,
                transport_offset: 34,
            },
            Some(0x0064),
        )
        .unwrap();
    let h = l.tx.transmit(&l.sim, segs.iter().copied(), opts).unwrap();
    assert_eq!(h.count, 2);
    let sent = l.sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(sent.bytes, f);
    assert_eq!(sent.descriptors, 2);
    // csum v2 on the 8168h: the checksum bits in opts2 with the offset,
    // the tag byte-swapped.
    assert_eq!(
        sent.opts2 & (v2::IPV4_CS | v2::TCP_CS),
        v2::IPV4_CS | v2::TCP_CS
    );
    assert_eq!((sent.opts2 >> v2::TCPHO_SHIFT) & 0x3ff, 34);
    assert_eq!(sent.opts2 & 0xffff, 0x6400);
    assert_ne!(sent.opts2 & TX_VLAN_TAG, 0);
    assert!(l.tx.reclaim(&l.sim, &h));
    // csum v1 on the 8169: the bits are in opts1.
    let mut l = live(model(Chip::Rtl8169sc));
    let opts = l
        .ctrl
        .tx_opts(
            TxOffload::Checksum {
                l3: L3::Ipv4,
                l4: L4::Udp,
                transport_offset: 34,
            },
            None,
        )
        .unwrap();
    let _ = l.transmit(&f, opts);
    let sent = l.sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert_eq!(
        sent.opts1 & (v1::IP_CS | v1::UDP_CS),
        v1::IP_CS | v1::UDP_CS
    );
    assert!(
        l.ctrl
            .tx_opts(
                TxOffload::Checksum {
                    l3: L3::Ipv6,
                    l4: L4::Tcp,
                    transport_offset: 54
                },
                None
            )
            .is_err()
    );
}

#[test]
fn rings_wrap_many_times() {
    for chip in [Chip::Rtl8168h, Chip::Rtl8125b] {
        let mut l = live(model(chip));
        let mut pending = std::collections::VecDeque::new();
        for i in 0..(3 * RING as usize + 5) {
            let f = test_frame(60 + i % 200);
            let (buf, h) = l.transmit(&f, TxOpts::default());
            pending.push_back((buf, h, f));
            while let Some((_, h, _)) = pending.front() {
                if !l.tx.reclaim(&l.sim, h) {
                    break;
                }
                pending.pop_front();
            }
            // And a frame the other way.
            let rf = test_frame(64 + i % 300);
            let r = l.inject(&rf).expect("received");
            assert_eq!(l.rx_bytes(&r), rf, "{chip:?} frame {i}");
            l.repost(&r);
        }
        assert!(pending.is_empty(), "every frame reclaimed");
        let n = l.sim.with_device(|m, _| m.transmitted().len());
        assert_eq!(n, 3 * RING as usize + 5);
        // The device's indices and the driver's agree after wrapping.
        assert_eq!(l.sim.with_device(|m, _| m.rx_index()), l.rx.cur().0);
        assert_eq!(l.sim.with_device(|m, _| m.tx_index()), l.tx.tail().0);
    }
}

#[test]
fn ring_full_is_reported_not_waited_on() {
    let mut l = live(model(Chip::Rtl8168h));
    // Turn the transmitter off so nothing completes.
    l.sim.with_device(|m, bus| {
        use pure_sim::{Device, Width};
        m.mmio_write(bus, pure_r8169::regs::CHIP_CMD.offset, Width::W8, 0x08);
    });
    let seg = [Segment::new(pure_sim::BusAddr(0x1000_0000), 60)];
    let mut n = 0;
    loop {
        match l
            .tx
            .transmit(&l.sim, seg.iter().copied(), TxOpts::default())
        {
            Ok(_) => n += 1,
            Err(TxError::RingFull { need: 1, free: 0 }) => break,
            Err(e) => panic!("{e:?}"),
        }
    }
    assert_eq!(n, RING - 1);
    assert!(l.tx.should_stop());
}

#[test]
fn receive_verdicts() {
    let mut l = live(model(Chip::Rtl8168h));
    // TCP over IPv4: hardware-verified checksum, FCS stripped.
    let f = ipv4_frame(6, 80);
    let r = l.inject(&f).unwrap();
    assert_eq!(
        r.verdict,
        RxVerdict::Deliver {
            len: f.len() as u16,
            checksum: RxChecksum::Good
        }
    );
    l.repost(&r);
    // A failed checksum is delivered as CHECKSUM_NONE.
    l.sim.with_device(|m, _| m.inject(Fault::RxChecksumFail));
    let r = l.inject(&ipv4_frame(17, 80)).unwrap();
    assert!(matches!(
        r.verdict,
        RxVerdict::Deliver {
            checksum: RxChecksum::None,
            ..
        }
    ));
    l.repost(&r);
    // VLAN: stripped into opts2.
    let mut tagged = vec![];
    tagged.extend_from_slice(&MAC);
    tagged.extend_from_slice(&PEER);
    tagged.extend_from_slice(&[0x81, 0x00, 0x20, 0x07, 0x88, 0xb5]);
    tagged.extend_from_slice(&[0xaa; 60]);
    let r = l.inject(&tagged).unwrap();
    assert_eq!(r.vlan, Some(0x2007));
    let got = l.rx_bytes(&r);
    assert_eq!(got.len(), tagged.len() - 4);
    assert_eq!(&got[12..14], &[0x88, 0xb5]);
    l.repost(&r);
    // A CRC error is dropped without RXALL...
    l.sim.with_device(|m, _| m.inject(Fault::RxCrcError));
    let r = l.inject(&test_frame(100)).unwrap();
    assert!(matches!(
        r.verdict,
        RxVerdict::Error {
            crc_error: true,
            ..
        }
    ));
    l.repost(&r);
    let ev = l.ctrl.handle_irq(&l.sim).unwrap();
    assert!(ev.rx);
    l.ctrl.irq_enable(&l.sim);
    // ... and delivered with it.
    l.rx.set_options(RxOptions {
        rx_all: true,
        ..l.rx.options()
    });
    l.sim.with_device(|m, _| m.inject(Fault::RxCrcError));
    let r = l.inject(&test_frame(100)).unwrap();
    assert!(matches!(r.verdict, RxVerdict::Deliver { len: 100, .. }));
}

#[test]
fn rx_exhaustion_then_recovery() {
    let mut l = live(model(Chip::Rtl8168h));
    let mut taken = vec![];
    for _ in 0..RING {
        taken.push(l.inject(&test_frame(100)).unwrap());
    }
    // Every descriptor is the driver's: the next frame is dropped with
    // RxOverflow (RxDescUnavail).
    let f = test_frame(100);
    assert!(!l.sim.with_device(|m, bus| m.inject_frame(bus, &f)));
    let ev = l.ctrl.handle_irq(&l.sim).unwrap();
    assert!(ev.rx_overflow && ev.rx);
    l.ctrl.irq_enable(&l.sim);
    for r in &taken {
        l.repost(r);
    }
    let r = l.inject(&f).unwrap();
    assert_eq!(l.rx_bytes(&r), f);
}

#[test]
fn lost_txpoll_is_recovered_by_the_repoll() {
    let mut l = live(model(Chip::Rtl8168h));
    l.sim.with_device(|m, _| m.inject(Fault::LostTxPoll));
    let (_b, h) = l.transmit(&test_frame(60), TxOpts::default());
    assert!(!l.tx.is_done(&l.sim, &h), "the kick was lost");
    // rtl_tx()'s "8168 hack": kick again while descriptors are pending.
    l.tx.repoll_if_pending(&l.sim);
    assert!(l.tx.reclaim(&l.sim, &h));
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 16, .. ProptestConfig::default() })]

    /// Any frame split into any segments arrives whole and in order.
    #[test]
    fn frames_survive_any_split(
        frames in prop::collection::vec((60usize..1500, prop::collection::vec(1usize..400, 1..5)), 1..12)
    ) {
        let mut l = live(model(Chip::Rtl8168h));
        let mut want = vec![];
        let mut keep = vec![];
        for (i, (len, cuts)) in frames.iter().enumerate() {
            let mut f = test_frame(*len);
            f[14] = i as u8;
            let mut segs = vec![];
            let mut off = 0;
            for c in cuts {
                if off >= f.len() { break; }
                let n = (*c).min(f.len() - off);
                let mut b = l.sim.alloc(n, 8);
                b.write_bytes(0, &f[off..off + n]);
                segs.push(Segment::new(b.bus_addr(), n as u32));
                keep.push(b);
                off += n;
            }
            if off < f.len() {
                let mut b = l.sim.alloc(f.len() - off, 8);
                b.write_bytes(0, &f[off..]);
                segs.push(Segment::new(b.bus_addr(), (f.len() - off) as u32));
                keep.push(b);
            }
            let h = l.tx.transmit(&l.sim, segs.iter().copied(), TxOpts::default()).unwrap();
            prop_assert!(l.tx.reclaim(&l.sim, &h));
            want.push(f);
        }
        let got: Vec<Vec<u8>> = l.sim.with_device(|m, _| m.transmitted().iter().map(|t| t.bytes.clone()).collect());
        prop_assert_eq!(got, want);
    }
}
