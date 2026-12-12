//! Property tests against the model: any sequence of frames (one to five
//! segments, any lengths a descriptor takes) queued in batches comes back
//! from the echo byte for byte and in order, the transmit ring releases
//! exactly what it queued, and any sequence of commands gets its own
//! answers.

mod common;

use core::time::Duration;

use common::*;
use mt76::wire::mcu::Cmd;
use mt76_model::ModelConfig;
use proptest::prelude::*;

fn frames() -> impl Strategy<Value = Vec<Vec<Vec<u8>>>> {
    let seg = proptest::collection::vec(any::<u8>(), 1..700);
    let frame = proptest::collection::vec(seg, 1..6);
    proptest::collection::vec(frame, 1..12)
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    #[test]
    fn echo_returns_every_frame_in_order(batch in frames(), per_kick in 1usize..5) {
        let mut w = world(ModelConfig::default());
        bring_up(&mut w);
        let mut want = Vec::new();
        let mut keep = Vec::new();
        let mut got: Vec<Vec<u8>> = Vec::new();
        let mut partial: Vec<u8> = Vec::new();
        for chunk in batch.chunks(per_kick) {
            for f in chunk {
                let parts: Vec<&[u8]> = f.iter().map(Vec::as_slice).collect();
                let (bufs, segs) = w.frame(&parts);
                keep.push(bufs);
                w.tx.push(&segs).unwrap();
                want.push(f.concat());
            }
            w.tx.kick(&w.sim);
            w.sim.advance(Duration::from_micros(100));
            prop_assert!(w.tx.reclaim().is_ok());
            while let Some(f) = w.rx.take(&w.sim) {
                partial.extend(w.rx_bytes(f.slot.0, f.done.len as usize));
                if !f.done.more {
                    got.push(core::mem::take(&mut partial));
                }
                let seg = hw::Segment::new(f.addr, RX_BUF);
                prop_assert!(w.rx.post(seg).unwrap().is_some());
            }
            w.rx.kick(&w.sim);
        }
        prop_assert!(w.tx.is_empty(), "every descriptor released");
        prop_assert_eq!(got, want);
    }

    #[test]
    fn commands_get_their_own_answers(addrs in proptest::collection::vec(any::<u32>(), 1..20)) {
        let mut w = world(ModelConfig::default());
        bring_up(&mut w);
        for a in addrs {
            let mut req = [0u8; 8];
            req[..4].copy_from_slice(&a.to_le_bytes());
            let (v, _) = w.sim.run(w.ctrl.mcu(&w.sim, Cmd::REG_READ, &req, &mut |_| {})).unwrap();
            prop_assert_eq!(v, a ^ 0x5a5a_5a5a);
        }
    }
}
