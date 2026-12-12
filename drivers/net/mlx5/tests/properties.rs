//! Property tests against the model: any sequence of sends (sizes,
//! buffer counts, batching) comes out of a loopback wire intact and in
//! order with the rings' accounting exact; any sequence of firmware page
//! requests leaves the driver's count, the pool and the firmware agreeing.

mod common;

use common::*;
use hw::DmaBuffer;
use mlx5::tx::{TxDone, TxFlags};
use mlx5_model::ModelConfig;
use proptest::prelude::*;

fn pump(sim: &S, eth: &mut Eth, got: &mut Vec<Vec<u8>>) {
    sim.tick();
    eth.eq.drain(sim, |_| {});
    eth.tx.note_event();
    while let Some(d) = eth.tx.reap(sim) {
        assert!(matches!(d, Ok(TxDone::Sent { .. })), "{d:?}");
    }
    eth.tx.rearm(sim);
    eth.rx.note_event();
    while let Some(r) = eth.rx.receive(sim) {
        let r = r.unwrap();
        assert_eq!(r.error, None);
        let b = &eth.bufs[usize::from(r.slot)];
        b.sync_for_cpu(0, r.len as usize);
        let mut v = vec![0u8; r.len as usize];
        b.read_bytes(0, &mut v);
        got.push(v);
    }
    eth.fill_rx(sim);
    eth.rx.rearm(sim);
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(24))]

    #[test]
    fn sends_arrive_intact_and_in_order(
        sends in proptest::collection::vec((1usize..=6, 14usize..=1500, any::<u8>(), 1usize..=3), 1..60)
    ) {
        let (sim, mut ctrl) = world(ModelConfig { loopback: true, ..ModelConfig::default() });
        bring_up(&sim, &mut ctrl);
        let mut eth = open_eth(&sim, &mut ctrl);
        eth.fill_rx(&sim);
        let mut sent = Vec::new();
        let mut got = Vec::new();
        let mut keep = Vec::new();
        let mut batch = 0;
        for (nsegs, len, seed, per_doorbell) in sends {
            let data = frame(len, seed);
            let mut segs = Vec::new();
            for c in data.chunks(len.div_ceil(nsegs)) {
                let (b, s) = tx_buf(&sim, c);
                keep.push(b);
                segs.push(s);
            }
            // a ring of 16 blocks and 16 receive buffers: flush first if
            // either could run out
            if eth.tx.free() < 4 || batch >= 8 {
                eth.tx.ring(&sim);
                pump(&sim, &mut eth, &mut got);
                batch = 0;
            }
            eth.tx.post(&segs, TxFlags::default()).expect("room after a flush");
            batch += 1;
            sent.push(data);
            if batch >= per_doorbell {
                eth.tx.ring(&sim);
                pump(&sim, &mut eth, &mut got);
                batch = 0;
            }
        }
        eth.tx.ring(&sim);
        pump(&sim, &mut eth, &mut got);
        prop_assert!(!eth.tx.has_pending());
        prop_assert_eq!(&got, &sent);
        let (bad, dropped) = sim.with_device(|m, _| (m.bad_wqes, m.rx_dropped));
        prop_assert_eq!((bad, dropped), (0, 0));
    }

    #[test]
    fn page_requests_balance(reqs in proptest::collection::vec(-30i32..60, 1..12)) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        for n in reqs {
            sim.with_device(|m, cx| m.request_pages(cx, n));
            ctrl.service(&sim);
            sim.run(ctrl.settle_pages(&sim)).unwrap();
            let held = sim.with_device(|m, _| m.pages_held());
            prop_assert_eq!(ctrl.pages_given() as usize, held);
            prop_assert_eq!(ctrl.pool().lent(), held);
        }
        sim.run(ctrl.teardown(&sim)).unwrap();
        prop_assert_eq!(ctrl.pool().lent(), 0);
    }
}
