//! Property tests through the model: random sequences of bulk OUT and IN
//! transfers (lengths around packet boundaries, scatter-gather requests,
//! zero-length packets) arrive intact and complete with the right
//! `actual`, and the ring indices stay consistent.

#![allow(
    clippy::std_instead_of_core,
    clippy::missing_panics_doc,
    clippy::many_single_char_names
)]

mod common;

use common::*;
use dwc3::Request;
use dwc3_model::{HostResult, ModelConfig};
use hw::{DmaBuffer, Segment};
use proptest::prelude::*;
use usb::wire::ch9::Speed;

#[derive(Debug, Clone)]
enum Op {
    /// The function asks for `ask` bytes; the host sends `send` (at most
    /// `ask`).
    Out { ask: u32, send: usize },
    /// The function sends `len` bytes in `segs` segments.
    In { len: usize, segs: usize, zero: bool },
}

fn op() -> impl Strategy<Value = Op> {
    let len = prop_oneof![0usize..8, 500usize..530, 1020usize..1030, 1usize..3000];
    prop_oneof![
        (len.clone(), any::<u16>()).prop_map(|(l, extra)| {
            let ask = (l as u32 + u32::from(extra % 700)).max(1);
            Op::Out { ask, send: l }
        }),
        (len, 1usize..4, any::<bool>()).prop_map(|(len, segs, zero)| Op::In { len, segs, zero }),
    ]
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, .. ProptestConfig::default() })]

    #[test]
    fn transfers_arrive_intact(ops in prop::collection::vec(op(), 1..24)) {
        let mut w = world(ModelConfig::default());
        let mut g = bring_up(&mut w);
        let mut f = Function::new(&w.sim);
        for h in plug(&mut w, &mut g, Speed::High) {
            f.route(&w.sim, &mut g, h);
        }
        enumerate(&mut w, &mut g, &mut f);
        for (i, o) in ops.iter().enumerate() {
            let cookie = i as u32;
            match *o {
                Op::Out { ask, send } => {
                    f.receive(&w.sim, &mut g, ask, cookie);
                    let d = pattern(send, i as u8);
                    w.sim.with_device(|m, _| m.bulk_out(2, &d, false));
                    let r = settle(&mut w, &mut g, &mut f);
                    if send != 0 && send % 512 == 0 && (send as u32) < ask {
                        // No short packet: the request stays open; end it.
                        prop_assert_eq!(&r, &[HostResult::BulkOut { ep: 2, sent: send }]);
                        let ep = f.out.as_mut().unwrap();
                        w.sim.run(g.dequeue(&w.sim, ep, cookie)).unwrap();
                        settle(&mut w, &mut g, &mut f);
                        let c = f.done.last().copied().unwrap();
                        prop_assert_eq!((c.cookie, c.status), (cookie, dwc3::Status::ConnReset));
                        continue;
                    }
                    let c = f.done.last().copied().unwrap();
                    prop_assert_eq!(c.cookie, cookie);
                    prop_assert_eq!(c.actual as usize, send);
                    let mut got = vec![0u8; send];
                    f.out_buf.sync_for_cpu(0, send);
                    f.out_buf.read_bytes(0, &mut got);
                    prop_assert_eq!(got, d);
                }
                Op::In { len, segs, zero } => {
                    let d = pattern(len, i as u8 ^ 0x5a);
                    f.in_buf.write_bytes(0, &d);
                    f.in_buf.sync_for_device(0, len);
                    let base = f.in_buf.bus_addr();
                    let cut = |k: usize| len * k / segs;
                    let s: Vec<Segment> = (0..segs)
                        .map(|k| Segment::new(base.offset(cut(k) as u64), (cut(k + 1) - cut(k)) as u32))
                        .collect();
                    let ep = f.inp.as_mut().unwrap();
                    let mut req = Request::new(&s, cookie);
                    req.zero = zero;
                    ep.queue(&w.sim, &req).unwrap();
                    g.kick(&w.sim, ep).unwrap();
                    w.sim.with_device(|m, _| m.bulk_in(3));
                    let r = settle(&mut w, &mut g, &mut f);
                    prop_assert_eq!(r, vec![HostResult::BulkIn { ep: 3, data: d }]);
                    let c = f.done.last().copied().unwrap();
                    prop_assert_eq!((c.cookie, c.actual as usize), (cookie, len));
                }
            }
            for e in [f.inp.as_ref(), f.out.as_ref()].into_iter().flatten() {
                prop_assert_eq!(e.in_flight(), 0);
                let (enq, deq) = e.indices();
                prop_assert_eq!(enq, deq);
            }
        }
    }
}
