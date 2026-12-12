//! The data path and the command channel against the model: frames out
//! through a WD page, back on RXQ (loopback) and released on RPQ; the
//! H2C/C2H channel (done-acks, an echo, a failing command, the register
//! mailbox); ring wrap-around and back-pressure.

mod common;

use common::*;
use hw::{BusAddr, DmaBuffer, Segment};
use rtw89::error::{Error, Fault, Invalid};
use rtw89::wire::bd::TxStatus;
use rtw89::wire::h2c::RegMsg;
use rtw89::wire::rxdesc::RxType;
use rtw89::wire::txwd::TxDesc;
use rtw89::{RxNext, TxDone};
use rtw89_model::ModelConfig;

/// Put `bytes` in fresh DMA memory, synced for the device, and describe it.
fn frame(sim: &S, bytes: &[u8]) -> (D, Segment) {
    let mut b = sim.alloc(bytes.len().max(8), 8);
    b.write_bytes(0, bytes);
    b.sync_for_device(0, bytes.len());
    let seg = Segment::new(b.bus_addr(), bytes.len() as u32);
    (b, seg)
}

fn body(len: usize, seq: u16) -> [u8; 24] {
    TxDesc {
        ch_dma: 0,
        wd_page: true,
        qsel: 0,
        mac_id: 1,
        pkt_size: len as u16,
        seq,
        ..TxDesc::default()
    }
    .encode_v0()
}

/// Every RXQ packet: (type, payload).
fn drain_rxq(sim: &S, rings: &mut Rings) -> Vec<(RxType, Vec<u8>)> {
    let mut out = Vec::new();
    rings.rxq.poll(sim).unwrap();
    while let RxNext::Buf(b) = rings.rxq.next_buf().unwrap() {
        let mut v = vec![0u8; usize::from(b.len)];
        rings.rxq.read(&b, 0, &mut v);
        out.push((b.desc.unwrap().kind(), v));
        rings.rxq.release(&b);
    }
    rings.rxq.publish(sim);
    out
}

fn release(sim: &S, rings: &mut Rings) -> Vec<TxDone> {
    let mut done = Vec::new();
    let Rings { rpq, ach0, .. } = rings;
    rpq.release_reports(sim, |r| done.push(ach0.on_release(&r).unwrap()))
        .unwrap();
    done
}

#[test]
fn frames_go_out_come_back_and_are_released() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let mut keep = Vec::new();
    let mut handles = Vec::new();
    for i in 0..5u16 {
        let bytes: Vec<u8> = (0..(100 + i * 37)).map(|b| (b as u8) ^ (i as u8)).collect();
        let (buf, seg) = frame(&sim, &bytes);
        keep.push((buf, bytes.clone()));
        handles.push(rings.ach0.transmit(&body(bytes.len(), i), seg).unwrap());
    }
    assert!(rings.ach0.needs_kick());
    rings.ach0.kick(&sim);
    sim.with_device(|m, _| {
        assert_eq!(m.stats.tx_frames, 5);
        for ((_, b, f), (_, want)) in m.transmitted.iter().zip(&keep) {
            assert_eq!(f, want);
            assert_eq!(
                TxDesc::decode(rtw89::wire::txwd::TxwdFormat::V0, b).mac_id,
                1
            );
        }
    });
    let done = release(&sim, &mut rings);
    assert_eq!(done.len(), 5);
    assert!(done.iter().all(|d| d.status == TxStatus::Done));
    assert_eq!(done.iter().map(|d| d.handle).collect::<Vec<_>>(), handles);
    assert_eq!(
        rings.ach0.in_flight(),
        0,
        "both halves done: every page free"
    );
    let rx = drain_rxq(&sim, &mut rings);
    assert_eq!(rx.len(), 5);
    for ((ty, p), (_, want)) in rx.iter().zip(&keep) {
        assert_eq!(*ty, RxType::Wifi);
        assert_eq!(p, want);
    }
}

#[test]
fn the_rings_wrap_many_times() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let (_buf, seg) = frame(&sim, &[0xab; 60]);
    let mut total = 0;
    for round in 0..20u16 {
        for i in 0..7 {
            rings.ach0.transmit(&body(60, round * 7 + i), seg).unwrap();
        }
        rings.ach0.kick(&sim);
        total += release(&sim, &mut rings).len();
        assert_eq!(drain_rxq(&sim, &mut rings).len(), 7);
    }
    assert_eq!(total, 140);
    assert_eq!(rings.ach0.in_flight(), 0);
}

#[test]
fn a_full_ring_pushes_back_until_reclaimed() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig {
        loopback: false,
        ..ModelConfig::rtl8852b()
    });
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let (_buf, seg) = frame(&sim, &[1; 32]);
    // 64 descriptors hold 63; queue without kicking.
    for i in 0..63 {
        rings.ach0.transmit(&body(32, i), seg).unwrap();
    }
    assert_eq!(
        rings.ach0.transmit(&body(32, 99), seg),
        Err(Invalid::RingFull)
    );
    rings.ach0.kick(&sim);
    // The device consumed everything; RPQ (32 buffers) holds 31 reports at a time.
    let mut n = 0;
    while n < 63 {
        let k = release(&sim, &mut rings).len();
        assert!(k > 0);
        n += k;
    }
    assert!(rings.ach0.transmit(&body(32, 100), seg).is_ok());
}

#[test]
fn a_reset_reports_unreleased_frames_dropped() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let (_buf, seg) = frame(&sim, &[7; 40]);
    for i in 0..3 {
        rings.ach0.transmit(&body(40, i), seg).unwrap();
    }
    let mut dropped = Vec::new();
    rings.ach0.reset(|d| dropped.push(d));
    assert_eq!(dropped.len(), 3);
    assert!(dropped.iter().all(|d| d.status == TxStatus::MacIdDrop));
    assert_eq!(rings.ach0.in_flight(), 0);
}

#[test]
fn an_unknown_release_report_is_a_fault() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let r = rtw89::wire::bd::Rpp {
        seq: 5,
        qsel: 0,
        status: TxStatus::Done,
        txch: 0,
        mac_id: 0,
    };
    assert_eq!(
        rings.ach0.on_release(&r),
        Err(Error::Device(Fault::Release { ch: 0, seq: 5 }))
    );
}

#[test]
fn h2c_commands_complete_on_their_done_ack() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let mut other = Vec::new();
    // An echo (category TEST) with a done-ack: the echo C2H goes to `deliver`.
    sim.run(ctrl.h2c_command(
        &sim,
        &mut rings.fwcmd,
        &mut rings.rxq,
        0,
        7,
        3,
        b"hello rtw89",
        |rx, b| {
            let mut v = vec![0u8; usize::from(b.len)];
            rx.read(b, 0, &mut v);
            other.push(v);
        },
    ))
    .unwrap();
    assert_eq!(other.len(), 1);
    assert_eq!(&other[0][8..], b"hello rtw89");
    // A MAC command.
    sim.run(ctrl.h2c_command(
        &sim,
        &mut rings.fwcmd,
        &mut rings.rxq,
        1,
        0x8,
        0x1,
        &[1, 2, 3, 4],
        |_, _| {},
    ))
    .unwrap();
    sim.with_device(|m, _| {
        let (h, p) = m.h2cs.last().unwrap();
        assert_eq!((h.cat, h.class, h.func, h.done_ack), (1, 8, 1, true));
        assert_eq!(p, &[1, 2, 3, 4]);
        // Sequence numbers count up from 0 after the download; every
        // fourth asks for a receive-ack (rtw89_h2c_pkt_set_hdr()).
        let seqs: Vec<_> = m
            .h2cs
            .iter()
            .skip(1)
            .map(|(h, _)| (h.seq, h.rec_ack))
            .collect();
        assert_eq!(seqs, [(0, true), (1, false)]);
    });
}

#[test]
fn a_failed_h2c_is_a_device_fault() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig {
        done_ack_ret: 3,
        ..ModelConfig::rtl8852b()
    });
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let e = sim
        .run(ctrl.h2c_command(
            &sim,
            &mut rings.fwcmd,
            &mut rings.rxq,
            1,
            0x8,
            0x1,
            &[],
            |_, _| {},
        ))
        .unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::H2cReturn {
            class: 8,
            func: 1,
            code: 3
        })
    );
}

#[test]
fn many_h2cs_reuse_slots_behind_the_multitag_window() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    for i in 0..200u32 {
        sim.run(ctrl.h2c_command(
            &sim,
            &mut rings.fwcmd,
            &mut rings.rxq,
            1,
            0x8,
            0x2,
            &i.to_le_bytes(),
            |_, _| {},
        ))
        .unwrap();
    }
    sim.with_device(|m, _| assert_eq!(m.h2cs.len(), 201));
}

#[test]
fn the_register_mailbox_round_trips() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    let msg = RegMsg::h2c(0, 6, [0, 0x1122_3344, 0x5566, 0]);
    let back = sim.run(ctrl.msg_reg(&sim, &msg, true)).unwrap().unwrap();
    assert_eq!(back.words, msg.words, "the model echoes the H2C words");
    assert_eq!(back.content_len(), 6);
    sim.with_device(|m, _| {
        assert_eq!(m.stats.h2c_regs, 1);
        assert_eq!(m.reg(rtw89::regs::C2HREG_CTRL.offset), 0, "released");
    });
}

#[test]
fn a_firmware_event_reaches_the_rx_owner() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.with_device(|m, cx| m.send_c2h(cx, 1, 5, 2, b"fw log line"));
    let irq = ctrl.irq_handle().take_irq();
    assert!(irq.rxq && !irq.fw_error);
    let rx = drain_rxq(&sim, &mut rings);
    assert_eq!(rx.len(), 1);
    assert_eq!(rx[0].0, RxType::C2h);
    assert_eq!(&rx[0].1[8..], b"fw log line");
    let _ = BusAddr(0);
}

#[test]
fn an_rx_ring_moves_as_its_buffers_and_state() {
    let (sim, mut ctrl, pci, mut rings) = world(ModelConfig::rtl8852b());
    bring_up(&sim, &mut ctrl, &pci, &mut rings);
    sim.with_device(|m, cx| m.send_c2h(cx, 1, 5, 2, b"before"));
    assert_eq!(drain_rxq(&sim, &mut rings).len(), 1);
    let Rings { rxq, .. } = rings;
    let s = rxq.state();
    let (bd, bufs) = rxq.into_buffers();
    let chip = ctrl.chip();
    let mut rxq = rtw89::RxRing::from_parts(
        sim.mmio(),
        rtw89::RxCh::Rxq,
        &chip.pci.dma.rx[0],
        &chip.pci.rings,
        chip.rxd,
        false,
        bd,
        bufs,
        2048,
        10,
        s,
    )
    .expect("state fits");
    assert_eq!(rxq.state(), s);
    sim.with_device(|m, cx| m.send_c2h(cx, 1, 5, 2, b"after"));
    rxq.poll(&sim).unwrap();
    let RxNext::Buf(b) = rxq.next_buf().unwrap() else {
        panic!("no packet")
    };
    let mut v = vec![0u8; usize::from(b.len)];
    rxq.read(&b, 0, &mut v);
    assert_eq!(&v[8..], b"after");
}
