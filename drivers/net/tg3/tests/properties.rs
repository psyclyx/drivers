//! Property tests of the data path against the model: random transmit
//! batches with random completion points, and random receive/repost
//! schedules, checked against a list model of the rings.

#![allow(clippy::many_single_char_names)]

mod common;

use std::collections::VecDeque;

use common::*;
use proptest::prelude::*;
use sim::DmaBuffer;
use tg3::tx::{Segment, TxError, TxHandle};
use tg3::{Rx, RxVerdict, TxOpts};
use tg3_model::Chip;

proptest! {
    #![proptest_config(ProptestConfig { cases: 24, ..ProptestConfig::default() })]

    /// Frames go out whole and in order; the queue's accounting matches a
    /// list of in-flight handles; a handle is done exactly when the chip's
    /// consumer has passed it.
    #[test]
    fn transmit_matches_a_list_model(batches in prop::collection::vec(
        (prop::collection::vec((1usize..=4, 60usize..=700), 1..12), any::<bool>()), 1..8)) {
        let mut l = live(model(Chip::Bcm5720));
        let mut outstanding: VecDeque<(TxHandle, Vec<u8>)> = VecDeque::new();
        let mut sent_total = 0usize;
        let mut seq = 0u8;
        for (frames, ring_now) in batches {
            for (nsegs, len) in frames {
                seq = seq.wrapping_add(1);
                let mut f = test_frame(len);
                f[20] = seq;
                let chunk = f.len().div_ceil(nsegs);
                let bufs: Vec<Dma> = f.chunks(chunk).map(|c| {
                    let mut b = l.sim.alloc(c.len(), 64);
                    b.write_bytes(0, c);
                    b.sync_for_device(0, c.len());
                    b
                }).collect();
                let segs: Vec<Segment> = bufs.iter().zip(f.chunks(chunk))
                    .map(|(b, c)| Segment::new(b.bus_addr(), c.len() as u32)).collect();
                match l.tx.enqueue(segs.iter().copied(), TxOpts::default()) {
                    Ok(h) => {
                        prop_assert_eq!(h.count as usize, segs.len());
                        outstanding.push_back((h, f));
                    }
                    Err(TxError::RingFull { .. }) => {}
                    Err(e) => prop_assert!(false, "{e:?}"),
                }
            }
            if ring_now {
                l.tx.ring_doorbell(&l.sim);
                let sent = l.sim.with_device(|m, _| m.take_transmitted());
                let s = l.sb.read(&l.sim);
                prop_assert!(l.tx.complete(s.tx_consumer).is_some());
                for frame in sent {
                    let (h, f) = outstanding.pop_front().expect("sent more than queued");
                    prop_assert!(l.tx.done(&h));
                    prop_assert_eq!(frame.bytes, f);
                    sent_total += 1;
                }
                prop_assert!(outstanding.iter().all(|(h, _)| !l.tx.done(h)));
                prop_assert_eq!(l.tx.in_flight(), outstanding.iter().map(|(h, _)| h.count).sum::<u32>());
            }
        }
        let _ = sent_total;
    }

    /// Every injected frame comes back once, from a buffer the caller
    /// posted, with its bytes; reposting in any order keeps the ring full.
    #[test]
    fn receive_matches_a_buffer_model(sizes in prop::collection::vec(60usize..=1500, 1..80),
                                      defer in prop::collection::vec(any::<bool>(), 80)) {
        let mut l = live(model(Chip::Bcm5761));
        let mut held: Vec<Rx> = Vec::new();
        for (i, len) in sizes.iter().enumerate() {
            if l.rx.posted() == 0 {
                for r in held.drain(..) { l.repost(&r); }
            }
            let mut f = test_frame(*len);
            f[30] = i as u8;
            let r = l.inject(&f).expect("received");
            let Rx::Frame { addr, verdict, .. } = r else { panic!("not a frame: {r:?}") };
            prop_assert!(l.bufs.iter().any(|b| b.bus_addr() == addr));
            let delivered = matches!(verdict, RxVerdict::Deliver { .. });
            prop_assert!(delivered, "verdict {:?}", verdict);
            prop_assert_eq!(l.rx_bytes(&r), f);
            if defer[i % defer.len()] { held.push(r); } else { l.repost(&r); }
            prop_assert_eq!(l.rx.posted() as usize + held.len(), PENDING as usize);
        }
    }
}
