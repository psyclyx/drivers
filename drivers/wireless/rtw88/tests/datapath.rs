//! The data path against the model: frames out on a TX queue and back on
//! the RX ring, reclaim from the `DOK` interrupt, wrap-around,
//! back-pressure, the RX tag, Linux's RX drops, and rings moved between
//! contexts as buffers plus a `Copy` state.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use rtw88::Invalid;
use rtw88::irq::bits::IMR_ROK;
use rtw88::queue::TxQueue;
use rtw88::rx::{RxNext, RxRing};
use rtw88::tx::TxRing;
use rtw88::wire::rxdesc::{RxDesc, RxDrop};
use rtw88::wire::txdesc::{TxDesc, qsel};
use rtw88_model::ModelConfig;

/// A frame in bus memory, filled and synced as a network stack would.
fn frame(sim: &S, n: usize, seed: u8) -> (D, Vec<u8>) {
    let bytes: Vec<u8> = (0..n).map(|i| (i as u8).wrapping_mul(3) ^ seed).collect();
    let mut b = sim.alloc(n, 8);
    b.write_bytes(0, &bytes);
    b.sync_for_device(0, n);
    (b, bytes)
}

fn data_desc(len: usize) -> TxDesc {
    TxDesc {
        tx_pkt_size: len as u16,
        offset: 48,
        ls: true,
        qsel: 0,
        ..TxDesc::default()
    }
}

/// Every frame on the RX ring, copied out.
fn drain(sim: &S, rxq: &mut RxRing<D, M>) -> Vec<Vec<u8>> {
    let mut out = Vec::new();
    rxq.poll(sim, u16::MAX).unwrap();
    while let RxNext::Buf(b) = rxq.next_buf() {
        assert!(b.tag_ok, "RX tag");
        let p = b.packet.unwrap();
        let mut v = vec![0u8; usize::from(p.len)];
        rxq.read(&b, 0, &mut v);
        if !p.c2h {
            out.push(v);
        }
        rxq.release(&b);
    }
    rxq.publish(sim);
    out
}

#[test]
fn a_frame_goes_out_and_comes_back() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    let irq = ctrl.irq_handle();
    let (buf, bytes) = frame(&sim, 300, 0x11);
    let slot = r
        .beq
        .transmit(&data_desc(300), Segment::new(buf.bus_addr(), 300))
        .unwrap();
    assert!(r.beq.needs_kick());
    r.beq.kick(&sim);
    assert!(sim.irq_asserted());
    let ev = irq.take_irq();
    assert!(ev.tx_done(TxQueue::Be) && ev.rx() && !ev.gone);
    let done = r.beq.reclaim().unwrap();
    assert_eq!(done.slots().collect::<Vec<_>>(), [slot]);
    let got = drain(&sim, &mut r.rxq);
    assert_eq!(got, core::slice::from_ref(&bytes));
    irq.enable(false);
    sim.with_device(|m, _| {
        let (q, d, f) = &m.transmitted[0];
        assert_eq!((*q, d.tx_pkt_size, d.qsel), (TxQueue::Be, 300, 0));
        assert_eq!(f, &bytes);
    });
}

#[test]
fn queues_force_their_queue_select() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8821c());
    bring_up(&sim, &mut ctrl, &mut r);
    let (buf, _) = frame(&sim, 64, 1);
    r.mgmt
        .transmit(&data_desc(64), Segment::new(buf.bus_addr(), 64))
        .unwrap();
    r.mgmt.kick(&sim);
    sim.with_device(|m, _| assert_eq!(m.transmitted[0].1.qsel, qsel::MGMT));
}

#[test]
fn rings_wrap_and_push_back() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822c());
    bring_up(&sim, &mut ctrl, &mut r);
    let mut sent = Vec::new();
    for round in 0..5u8 {
        // Fill the ring: one descriptor always stays free.
        let mut n = 0;
        loop {
            let (buf, bytes) = frame(&sim, 100 + usize::from(round), round ^ n as u8);
            match r.beq.transmit(
                &data_desc(bytes.len()),
                Segment::new(buf.bus_addr(), bytes.len() as u32),
            ) {
                Ok(_) => {
                    sent.push(bytes);
                    n += 1;
                }
                Err(e) => {
                    assert_eq!(e, Invalid::RingFull);
                    break;
                }
            }
        }
        assert_eq!(n, TX_LEN - 1);
        assert!(r.beq.should_stop());
        r.beq.kick(&sim);
        let done = r.beq.reclaim().unwrap();
        assert_eq!(done.count, TX_LEN - 1);
        assert!(r.beq.may_wake());
        // The RX ring holds fewer than were sent; the rest waits in the
        // device until buffers come back.
        let mut got = Vec::new();
        for _ in 0..4 {
            got.extend(drain(&sim, &mut r.rxq));
        }
        assert_eq!(got.len(), usize::from(TX_LEN - 1), "round {round}");
        assert_eq!(&got[..], &sent[sent.len() - got.len()..]);
    }
}

#[test]
fn the_budget_limits_a_pass() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    for i in 0..5u8 {
        let (buf, b) = frame(&sim, 80, i);
        r.beq
            .transmit(&data_desc(b.len()), Segment::new(buf.bus_addr(), 80))
            .unwrap();
    }
    r.beq.kick(&sim);
    assert_eq!(r.rxq.poll(&sim, 2).unwrap(), 2);
    let mut n = 0;
    while let RxNext::Buf(b) = r.rxq.next_buf() {
        r.rxq.release(&b);
        n += 1;
    }
    assert_eq!((n, r.rxq.publish(&sim)), (2, 2));
    assert_eq!(r.rxq.poll(&sim, 64).unwrap(), 3);
}

#[test]
fn linux_drops_bad_rx_descriptors_but_recycles_their_buffers() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    sim.with_device(|m, cx| {
        m.send_c2h(cx, 0x27, 1, &[1, 2, 3]);
    });
    r.rxq.poll(&sim, 8).unwrap();
    let RxNext::Buf(b) = r.rxq.next_buf() else {
        panic!("a C2H")
    };
    let c = r.rxq.c2h(&b).unwrap();
    assert_eq!((c.id, c.seq, c.len), (0x27, 1, 3));
    r.rxq.release(&b);
    r.rxq.publish(&sim);
    // A descriptor with an impossible rate.
    let d = RxDesc {
        pkt_len: 100,
        rate: 0x60,
        ..RxDesc::default()
    };
    assert_eq!(d.check(rtw88::rx::RX_BUF_SIZE), Err(RxDrop::Invalid));
}

#[test]
fn an_rx_ring_moves_between_contexts() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    let mut sent = Vec::new();
    for i in 0..3u8 {
        let (buf, b) = frame(&sim, 60, i);
        r.beq
            .transmit(&data_desc(60), Segment::new(buf.bus_addr(), 60))
            .unwrap();
        sent.push(b);
    }
    r.beq.kick(&sim);
    assert_eq!(drain(&sim, &mut r.rxq).len(), 3);
    let st = r.rxq.state();
    let Rings { rxq, beq, .. } = r;
    let (bd, bufs) = rxq.into_buffers();
    let mut rxq = RxRing::from_parts(sim.mmio(), bd, bufs, RX_BUF, st).expect("state fits");
    let tst = beq.state();
    let (tbd, slots) = beq.into_buffers();
    let mut beq = TxRing::from_parts(sim.mmio(), TxQueue::Be, 48, tbd, slots, SLOT, tst).unwrap();
    let (buf, b) = frame(&sim, 70, 9);
    beq.transmit(&data_desc(70), Segment::new(buf.bus_addr(), 70))
        .unwrap();
    beq.kick(&sim);
    assert_eq!(drain(&sim, &mut rxq), [b]);
    assert!(
        RxRing::<D, M>::from_parts(sim.mmio(), sim.alloc(8, 8), sim.alloc(8, 8), RX_BUF, st)
            .is_none()
    );
}

#[test]
fn interrupts_are_masked_until_enabled() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8723d());
    bring_up(&sim, &mut ctrl, &mut r);
    let irq = ctrl.irq_handle();
    let (buf, _) = frame(&sim, 64, 2);
    r.beq
        .transmit(&data_desc(64), Segment::new(buf.bus_addr(), 64))
        .unwrap();
    r.beq.kick(&sim);
    let ev = irq.take_irq();
    assert!(ev.rx());
    assert!(!sim.irq_asserted(), "masked while being handled");
    // NAPI polls: ROK stays masked.
    irq.enable(true);
    assert_eq!(
        sim.with_device(|m, _| m.reg(rtw88::regs::HIMR0.offset)) & IMR_ROK,
        0
    );
    drain(&sim, &mut r.rxq);
    irq.enable(false);
    assert!(!sim.irq_asserted());
}

#[test]
fn a_flush_waits_for_the_device_index() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    bring_up(&sim, &mut ctrl, &mut r);
    let (buf, _) = frame(&sim, 64, 3);
    r.beq
        .transmit(&data_desc(64), Segment::new(buf.bus_addr(), 64))
        .unwrap();
    // Not kicked: the device never consumes it.
    let e = sim.run(ctrl.flush_tx(&sim, &r.beq)).unwrap_err();
    assert!(matches!(
        e,
        rtw88::Error::Timeout {
            waiting_for: rtw88::Wait::TxFlush(1),
            ..
        }
    ));
    r.beq.kick(&sim);
    sim.run(ctrl.flush_tx(&sim, &r.beq)).unwrap();
    sim.run(ctrl.flush_prio_queues(&sim, 0xf)).unwrap();
}

#[test]
fn the_wrong_queue_or_memory_is_refused() {
    let sim = sim::Sim::new(
        rtw88_model::Rtw88Model::new(ModelConfig::rtl8822b()),
        sim::DMA_BASE,
    );
    let r = TxRing::new(
        sim.mmio(),
        TxQueue::Bcn,
        48,
        sim.alloc(64, 8),
        sim.alloc(64, 8),
        2,
        48,
    );
    assert!(r.is_err());
    let r = TxRing::new(
        sim.mmio(),
        TxQueue::Be,
        48,
        sim.alloc(64, 8),
        sim.alloc(64, 8),
        4,
        48,
    );
    assert!(matches!(
        r,
        Err(rtw88::Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    let high = hw::dma::HostDma::new([0u8; 4096], hw::BusAddr(0x1_0000_0000));
    let r = RxRing::new(
        sim.mmio(),
        high,
        hw::dma::HostDma::new([0u8; 4096], hw::BusAddr(0)),
        2,
        1024,
    );
    assert!(matches!(
        r,
        Err(rtw88::Error::Invalid(Invalid::BufferAddress))
    ));
    let mut ok = TxRing::new(
        sim.mmio(),
        TxQueue::Be,
        48,
        sim.alloc(64, 8),
        sim.alloc(4 * 48, 8),
        4,
        48,
    )
    .unwrap();
    let e = ok.transmit(&data_desc(10), Segment::new(hw::BusAddr(0xffff_fff8), 16));
    assert_eq!(e, Err(Invalid::BufferAddress));
}
