//! Property tests against the model: any command payload the queue copies
//! comes back from the echo command byte for byte, whatever the queue
//! position; any sequence of frames and reclaims keeps the TX queue's
//! accounting equal to the frames the firmware has not yet confirmed. On
//! every generation, the section-loaded ones included.

mod common;

use common::*;
use hw::{DmaBuffer, Segment};
use iwlwifi::ctrl::Inbound;
use iwlwifi::queue::txq::TxError;
use iwlwifi::wire::cmd::{CmdId, IWL_MAX_CMD_PAYLOAD_SIZE, op};
use iwlwifi_model::ModelConfig;
use proptest::prelude::*;

fn gen_cfg(g: u8) -> ModelConfig {
    match g % 6 {
        0 => ModelConfig::ax200(),
        1 => ModelConfig::ax210(),
        2 => ModelConfig::bz(),
        3 => ModelConfig::ac7260(),
        4 => ModelConfig::ac8260(),
        _ => ModelConfig::ac9260(),
    }
}

proptest! {
    #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 2 } else { 24 }, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn echo_any_payload(g in 0u8..6, lens in prop::collection::vec(0usize..=IWL_MAX_CMD_PAYLOAD_SIZE, 1..40), seed in any::<u8>()) {
        let mut w = world(gen_cfg(g));
        w.bring_up();
        for (i, len) in lens.iter().enumerate() {
            let p: Vec<u8> = (0..*len).map(|j| (j as u8).wrapping_mul(13).wrapping_add(seed ^ i as u8)).collect();
            let mut resp = vec![0u8; IWL_MAX_CMD_PAYLOAD_SIZE];
            let r = w.sim.run(w.ctrl.send_cmd(&w.sim, CmdId::legacy(op::ECHO_CMD), &p, &mut resp, nothing_else)).unwrap();
            prop_assert_eq!(r.len, *len);
            prop_assert_eq!(&resp[..*len], &p[..]);
        }
        prop_assert_eq!(w.ctrl.cmd_queue().in_flight(), 0);
    }

    #[test]
    fn frames_and_reclaims(g in 0u8..6, ops in prop::collection::vec((any::<bool>(), 1usize..1200), 1..60)) {
        let mut w = world(gen_cfg(g));
        w.bring_up();
        let mut q = if w.ctrl.info().boot.host_loads() {
            txq_gen1(&mut w, 6, 2, 0).0
        } else {
            let mut q = txq(&w, 16);
            let ver = if g % 6 == 0 { 0 } else { 3 };
            w.sim.run(w.ctrl.alloc_txq(&w.sim, &mut q, 1, 0, ver, nothing_else)).unwrap();
            q
        };
        let mut buf = w.sim.alloc(1200, 64);
        buf.write_bytes(0, &[0x5a; 1200]);
        buf.sync_for_device(0, 1200);
        let mut outstanding = 0u32;
        let mut sent = 0usize;
        for (send, len) in ops {
            if send {
                // The TX command's `len` is the frame's.
                let mut tx_cmd = [1u8; 60];
                tx_cmd[..2].copy_from_slice(&(len as u16).to_le_bytes());
                match q.transmit(&w.sim, &tx_cmd, len as u16, &[Segment::new(buf.bus_addr(), len as u32)]) {
                    Ok(_) => { outstanding += 1; sent += 1; }
                    Err(TxError::RingFull { free }) => prop_assert!(free < 3),
                    Err(e) => prop_assert!(false, "{e:?}"),
                }
            } else {
                let mut ssn = None;
                let mut echoes = 0;
                w.ctrl.poll(&w.sim, |ib| {
                    if let Inbound::Notification(_) = ib {
                        match header(&ib).opcode {
                            op::TX_CMD => { let p = payload(&ib); ssn = Some(u16::from_le_bytes([p[44], p[45]]) & 0xfff); }
                            op::REPLY_RX_MPDU_CMD => echoes += 1,
                            _ => {}
                        }
                    }
                }).unwrap();
                let _ = echoes;
                if let Some(s) = ssn {
                    let (_, n) = q.reclaim(&w.sim, s).expect("ssn within the frames in flight");
                    outstanding -= n;
                }
                prop_assert_eq!(outstanding, 0, "every frame sent so far is confirmed by one poll");
            }
            prop_assert_eq!(q.in_flight(), outstanding);
        }
        w.sim.with_device(|d, _| assert_eq!(d.stats().frames.len(), sent));
    }
}
