//! The host command channel and the data path against the model's
//! firmware: echo commands through the async wrapper and the sync
//! primitives, command-queue wrap-around, TX queue allocation (both
//! command versions), frames out and echoed back, TX reclaim from the
//! firmware's response, firmware notifications.

mod common;

use common::*;
use hw::{BusAddr, DmaBuffer, Segment};
use iwlwifi::ctrl::Inbound;
use iwlwifi::queue::txq::TxError;
use iwlwifi::wire::cmd::{CmdId, group, op};
use iwlwifi_model::ModelConfig;

fn up(m: ModelConfig) -> World {
    let mut w = world(m);
    w.bring_up();
    w
}

#[test]
fn echo_through_send_cmd() {
    for m in [
        ModelConfig::ax200(),
        ModelConfig::ax210(),
        ModelConfig::bz(),
    ] {
        let mut w = up(m);
        let payload: Vec<u8> = (0..100u8).collect();
        let mut resp = [0u8; 128];
        let r = w
            .sim
            .run(w.ctrl.send_cmd(
                &w.sim,
                CmdId::legacy(op::ECHO_CMD),
                &payload,
                &mut resp,
                nothing_else,
            ))
            .expect("echo");
        assert_eq!(r.len, 100);
        assert_eq!(&resp[..100], &payload[..]);
        assert_eq!(r.hdr.opcode, op::ECHO_CMD);
        assert_eq!(w.ctrl.cmd_queue().in_flight(), 0);
        w.sim.with_device(|d, _| {
            assert_eq!(
                d.stats().commands.last().unwrap(),
                &(0, op::ECHO_CMD, payload.clone())
            );
        });
    }
}

#[test]
fn commands_wrap_the_queue() {
    let mut w = up(ModelConfig::ax200());
    let window = w.ctrl.cmd_queue().window();
    for i in 0..(3 * window + 5) {
        let p = [i as u8; 13];
        let mut resp = [0u8; 13];
        w.sim
            .run(w.ctrl.send_cmd(
                &w.sim,
                CmdId::legacy(op::ECHO_CMD),
                &p,
                &mut resp,
                nothing_else,
            ))
            .expect("echo");
        assert_eq!(resp, p);
    }
    // 22000: pointers wrap at max_tfd_queue_size (256), slots at the window.
    let p = w.ctrl.cmd_queue().pointers();
    assert_eq!(p.write(), (3 * window + 5) % 256);
}

#[test]
fn sync_primitives_without_an_executor() {
    let mut w = up(ModelConfig::ax210());
    let mut seqs = Vec::new();
    for i in 0..4u8 {
        seqs.push(
            w.ctrl
                .submit_cmd(&w.sim, CmdId::legacy(op::ECHO_CMD), &[i; 24], &[])
                .unwrap(),
        );
    }
    assert_eq!(w.ctrl.cmd_queue().in_flight(), 4);
    let mut got = Vec::new();
    w.sim.tick();
    w.ctrl
        .poll(&w.sim, |ib| {
            if let Inbound::Response { seq, .. } = ib {
                got.push((seq, payload(&ib)));
            }
        })
        .unwrap();
    assert_eq!(got.len(), 4);
    for (i, (seq, p)) in got.iter().enumerate() {
        assert_eq!(*seq, seqs[i]);
        assert_eq!(p, &vec![i as u8; 24]);
    }
    assert_eq!(w.ctrl.cmd_queue().in_flight(), 0);
}

#[test]
fn firmware_notifications_are_delivered() {
    let mut w = up(ModelConfig::ax210());
    w.sim
        .with_device(|d, cx| d.notify(cx, 0xf7, group::SYSTEM, b"temperature"));
    let mut seen = Vec::new();
    w.ctrl
        .poll(&w.sim, |ib| {
            assert!(matches!(ib, Inbound::Notification(_)));
            seen.push((header(&ib).opcode, header(&ib).group, payload(&ib)));
        })
        .unwrap();
    assert_eq!(seen, [(0xf7, group::SYSTEM, b"temperature".to_vec())]);
}

/// The SCD SSN the model puts after the TX response's status.
fn ssn_of(tx_resp: &[u8]) -> u16 {
    u16::from_le_bytes([tx_resp[44], tx_resp[45]]) & 0xfff
}

fn tx_round_trip(m: ModelConfig, cmd_ver: u8) {
    let mut w = up(m);
    let mut q = txq(&w, 64);
    let qid = w
        .sim
        .run(
            w.ctrl
                .alloc_txq(&w.sim, &mut q, 1 << 0, 0, cmd_ver, nothing_else),
        )
        .expect("queue allocated");
    assert_eq!(qid, 4);
    assert_eq!(q.qid(), Some(4));
    w.sim.with_device(|d, _| assert_eq!(d.txqs(), [(4, 64)]));

    // A frame: a 40-byte TX command (with its 802.11 header) and a payload
    // segment the "network stack" filled and synced.
    let mut frame = w.sim.alloc(1500, 64);
    let body: Vec<u8> = (0..1500u32).map(|i| (i * 7) as u8).collect();
    frame.write_bytes(0, &body);
    frame.sync_for_device(0, 1500);
    let tx_cmd = [0x42u8; 40];
    let mut slots = Vec::new();
    for _ in 0..3 {
        slots.push(
            q.transmit(
                &w.sim,
                &tx_cmd,
                1500,
                &[Segment::new(frame.bus_addr(), 1500)],
            )
            .unwrap(),
        );
    }
    assert_eq!(q.in_flight(), 3);
    w.sim.with_device(|d, _| {
        let f = &d.stats().frames;
        assert_eq!(f.len(), 3);
        assert_eq!(f[0].0, 4);
        assert_eq!(&f[0].1[..40], &tx_cmd[..]);
        assert_eq!(f[0].2, body);
    });
    let mut ssn = None;
    let mut echoed = 0;
    w.ctrl
        .poll(&w.sim, |ib| match header(&ib).opcode {
            op::TX_CMD => {
                assert!(
                    matches!(ib, Inbound::Notification(_)),
                    "TX responses are not command responses"
                );
                ssn = Some(ssn_of(&payload(&ib)));
            }
            op::REPLY_RX_MPDU_CMD => {
                assert_eq!(payload(&ib), body);
                echoed += 1;
            }
            o => panic!("unexpected opcode {o:#x}"),
        })
        .unwrap();
    assert_eq!(echoed, 3);
    let ssn = ssn.expect("TX responses");
    assert_eq!(q.reclaim(&w.sim, ssn), Some((0, 3)));
    assert_eq!(q.in_flight(), 0);
    let _ = BusAddr(0);
}

#[test]
fn tx_queue_alloc_v0_and_frames_echo() {
    tx_round_trip(ModelConfig::ax200(), 0);
}

#[test]
fn tx_queue_alloc_v3_and_frames_echo() {
    tx_round_trip(ModelConfig::ax210(), 3);
    tx_round_trip(ModelConfig::bz(), 4);
}

#[test]
fn transmit_before_allocation_is_refused() {
    let w = up(ModelConfig::ax210());
    let mut q = txq(&w, 16);
    assert_eq!(
        q.transmit(&w.sim, &[0; 40], 10, &[]),
        Err(TxError::NotActive)
    );
}
