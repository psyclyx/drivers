//! Gathered WAN traffic and page-backed receive over the GSI model.
mod common;
use common::stop;
use hw::{ByteSource, Window};
use qcom_gsi::{Part, Prefetch, Slot};
use qcom_ipa::{
    Buffer, Data, Endpoint, Error, Fragment, Invalid, Owner,
    data::pages::{DropReason, Message, Mode, Pages, Step},
    endpoint::Aggregation,
};
use qcom_ipa_model::fixture::{self as f, COAL, DOWN, Dma, Map, System};

fn uplink(
    prefetch: Prefetch,
    threshold: u8,
    mut run: impl FnMut(&System, &mut f::Engine, &mut Data<'_, '_, Window<Map>, Dma>),
) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut entries = [Slot::new(); 16];
    let mut channel = f::ring(&s, pipes[2], &mut entries);
    channel.channel = channel.channel.managed(prefetch, threshold);
    let mut q = f::group(&s, s.mmio(), 6, [channel]);
    s.run(g.setup(&s, &mut q)).unwrap();
    s.run(g.start(&s, &mut q)).unwrap();
    let mut slots: [_; 8] = core::array::from_fn(|_| Buffer::new(s.alloc(256, 64)));
    let mut tx = Data::new(q, [pipes[2]], &mut slots).unwrap();
    run(&s, &mut g, &mut tx);
    s.run(g.release(&s, tx.queue_mut())).unwrap();
    while tx.cancelled().unwrap().is_some() {}
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    check(&s);
}
fn check(s: &System) {
    let records = s.records();
    assert_eq!(probe::audit::fences(&records, f::MAP).next(), None);
    assert_eq!(
        probe::audit::sync(&records, f::MAP)
            .publishing(|io| f::publication(io.offset, io.value))
            .next(),
        None
    );
}
#[test]
fn gather_across_ring_wrap_and_release_whole_chain() {
    uplink(Prefetch::Smart, 3, |s, _, tx| {
        assert_eq!(tx.fragment_limit(0), Ok(3));
        let ranges = [
            Fragment::new(6, 17, 4),
            Fragment::new(1, 22, 7),
            Fragment::new(5, 252, 4),
        ];
        let mut work = [Part::Nop; 4];
        for seq in 0..13 {
            tx.write(6, 17, &[seq, 1, 2, 3]).unwrap();
            tx.write(1, 22, b"payload").unwrap();
            tx.write(5, 252, b"tail").unwrap();
            tx.stage_gather(0, &ranges, &mut work, false).unwrap();
            assert_eq!(tx.queue().pending(), 1);
            for r in ranges {
                assert!(!tx.available(r.slot));
                assert_eq!(tx.write(r.slot, 0, b"busy"), Err(Invalid::Busy.into()));
            }
            tx.send(s, 0, 3, b"regular").unwrap();
            assert_eq!(tx.queue().pending(), 2);
            let done = tx.poll(s).unwrap().unwrap();
            assert_eq!((done.slot, done.length, done.fragments), (6, 15, 3));
            for r in ranges {
                assert!(tx.available(r.slot));
            }
            assert!(!tx.available(3));
            assert_eq!(tx.poll(s).unwrap().unwrap().fragments, 1);
            s.with_device(|m, _| {
                let mut bytes = vec![seq, 1, 2, 3];
                bytes.extend(b"payloadtail");
                assert_eq!(m.output.pop_front().unwrap().bytes, bytes);
                assert_eq!(m.output.pop_front().unwrap().bytes, b"regular");
            });
        }
    });
}
#[test]
fn failed_admission_preserves_every_fragment_and_doorbell() {
    uplink(Prefetch::Free, 2, |s, g, tx| {
        assert_eq!(tx.fragment_limit(0), Ok(4));
        let mut work = [Part::Nop; 7];
        let good = Fragment::new(0, 0, 8);
        let other = Fragment::new(1, 0, 8);
        for bad in [
            good,
            Fragment::new(8, 0, 1),
            Fragment::new(1, 0, 0),
            Fragment::new(1, usize::MAX, 1),
            Fragment::new(1, 255, 2),
        ] {
            assert!(tx.send_gather(s, 0, &[good, bad], &mut work).is_err());
        }
        let many: Vec<_> = (0..5).map(|slot| Fragment::new(slot, 0, 8)).collect();
        assert!(tx.send_gather(s, 0, &many, &mut work).is_err());
        assert!(tx.stage_gather(0, &[], &mut work, false).is_err());
        assert!(
            tx.stage_gather(0, &[good, other], &mut work[..1], true)
                .is_err()
        );
        assert_eq!(tx.queue().pending(), 0);
        assert_eq!(tx.queue().free(0), Ok(15));
        assert!(tx.available(0) && tx.available(1));
        s.with_device(|m, _| assert_eq!(m.output.len(), 0));
        s.with_device(|m, _| m.gsi.defer = true);
        tx.send_gather(s, 0, &[other, good], &mut work).unwrap();
        tx.stage_gather(0, &many[2..], &mut work, true).unwrap();
        s.run(g.reset(s, tx.queue_mut())).unwrap();
        assert_eq!(tx.cancelled(), Ok(Some(1)));
        assert_eq!(tx.cancelled(), Ok(Some(2)));
        assert_eq!(tx.cancelled(), Ok(None));
        for r in many {
            assert!(tx.available(r.slot));
        }
    });
}
type Pool<'a, 'b> = Pages<'a, 'b, Window<Map>, Dma, 2>;
fn downlink(modes: [Mode; 2], run: impl FnOnce(&System, &mut f::Engine, &mut Pool<'_, '_>)) {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut regular = [Slot::new(); 16];
    let mut coal = [Slot::new(); 16];
    let mut queue = f::group(
        &s,
        s.mmio(),
        4,
        [
            f::ring(&s, pipes[3], &mut regular),
            f::ring(&s, pipes[4], &mut coal),
        ],
    );
    s.run(g.setup(&s, &mut queue)).unwrap();
    s.run(g.start(&s, &mut queue)).unwrap();
    let mut pages: [_; 8] = core::array::from_fn(|_| Buffer::new(s.alloc(128, 64)));
    let mut p = Pages::new(queue, [pipes[3], pipes[4]], &mut pages, modes).unwrap();
    run(&s, &mut g, &mut p);
    s.run(g.release(&s, p.queue_mut())).unwrap();
    p.discard(|_| {}).unwrap();
    for slot in 0..8 {
        assert!(p.available(slot));
    }
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
    check(&s);
}
fn feed(s: &System, channel: u8, ordinal: usize, vector: u8, data: &[u8], end: bool) {
    s.with_device(|m, cx| assert!(m.gsi.page(cx, channel, ordinal, data, vector, end)));
}
fn ready(s: &System, p: &mut Pool<'_, '_>) -> Message {
    let Step::Ready(r) = p.poll(s).unwrap().unwrap() else {
        panic!("expected a completed page chain");
    };
    assert_eq!(p.ready(), Some(r));
    assert_eq!(p.poll(s), Err(Invalid::Busy.into()));
    r
}
fn more(s: &System, p: &mut Pool<'_, '_>, slot: usize) {
    let Step::More(r) = p.poll(s).unwrap().unwrap() else {
        panic!("expected an intermediate page");
    };
    assert_eq!(r.slot, slot);
    assert!(!p.available(slot));
    assert!(p.packet().is_err());
    assert!(p.post(s, r.lane, slot).is_err());
}
const PAGE: Mode = Mode::Pages {
    bytes: 96,
    limit: 192,
};
#[test]
fn interleaved_pages_match_lane_and_gci_vector() {
    downlink([PAGE; 2], |s, _, p| {
        for slot in 0..8 {
            p.post(s, usize::from(slot > 1), slot).unwrap();
        }
        feed(s, 8, 1, 2, b"abc", false);
        feed(s, 8, 0, 3, b"123", false);
        feed(s, 7, 0, 0, b"X", false);
        feed(s, 8, 1, 2, b"def", true);
        more(s, p, 3);
        more(s, p, 2);
        more(s, p, 0);
        assert_eq!(p.held(), 3);
        let msg = ready(s, p);
        assert_eq!(
            (msg.last.endpoint, msg.last.vector, msg.pages, msg.bytes),
            (COAL, Some(2), 2, 6)
        );
        let packet = p.packet().unwrap();
        assert_eq!(
            packet.parts().map(|(slot, _)| slot).collect::<Vec<_>>(),
            [3, 5]
        );
        let mut exact = [0; 6];
        assert_eq!(packet.copy(&mut exact[..5]), None);
        assert_eq!(exact, [0; 6]);
        assert_eq!(packet.copy(&mut exact), Some(6));
        assert_eq!(&exact, b"abcdef");
        packet.read_into(1, &mut exact[1..5]);
        assert_eq!(&exact, b"abcdef");
        assert_eq!(packet.u32_at(1), u32::from_le_bytes(*b"bcde"));
        let mut ids = Vec::new();
        p.release(|i| ids.push(i)).unwrap();
        assert_eq!(ids, [3, 5]);
        assert_eq!(p.held(), 2);
        assert!(p.available(3) && p.available(5));
        feed(s, 7, 0, 0, b"Y", true);
        let msg = ready(s, p);
        assert_eq!(
            (msg.last.endpoint, msg.last.vector, msg.pages, msg.bytes),
            (DOWN, None, 2, 2)
        );
        assert_eq!(p.packet().unwrap().u16_at(0), u16::from_le_bytes(*b"XY"));
        p.release(|_| {}).unwrap();
        feed(s, 8, 0, 3, b"456", true);
        assert_eq!(ready(s, p).bytes, 6);
        p.packet().unwrap().copy(&mut exact).unwrap();
        assert_eq!(&exact, b"123456");
        p.release(|_| {}).unwrap();
        assert_eq!(p.held(), 0);
        assert!(p.release(|_| {}).is_err());
    });
}
#[test]
fn drop_split_single_and_overlong_pages_until_terminator() {
    downlink([Mode::Single, PAGE], |s, _, p| {
        for slot in 0..8 {
            p.post(s, usize::from(slot >= 3), slot).unwrap();
        }
        for (end, reason) in [
            (false, Some(DropReason::Split)),
            (true, Some(DropReason::Trailing)),
            (true, None),
        ] {
            feed(s, 7, 0, 0, b"test", end);
            assert_eq!(ready(s, p).dropped, reason);
            assert_eq!(p.packet().is_ok(), reason.is_none());
            p.release(|_| {}).unwrap();
        }
        feed(s, 8, 0, 1, &[1; 96], false);
        feed(s, 8, 0, 1, &[2; 96], false);
        feed(s, 8, 0, 1, &[3; 4], false);
        more(s, p, 3);
        more(s, p, 4);
        let msg = ready(s, p);
        assert_eq!(
            (msg.dropped, msg.bytes, msg.pages),
            (Some(DropReason::Oversize), 0, 3)
        );
        assert!(p.packet().is_err());
        p.release(|_| {}).unwrap();
        feed(s, 8, 0, 1, b"ignored", true);
        assert_eq!(ready(s, p).dropped, Some(DropReason::Trailing));
        p.release(|_| {}).unwrap();
        feed(s, 8, 0, 1, b"ok", true);
        assert_eq!(ready(s, p).bytes, 2);
    });
}
#[test]
fn full_pool_cannot_deadlock_or_disclose_invalid_bytes() {
    downlink([Mode::Lan, PAGE], |s, _, p| {
        for i in 0..8 {
            p.post(s, 1, i).unwrap();
        }
        for i in 0..8 {
            feed(s, 8, 0, 4, b"X", false);
            if i < 7 {
                more(s, p, i);
            }
        }
        assert_eq!(ready(s, p).dropped, Some(DropReason::Exhausted));
        p.release(|_| {}).unwrap();
        p.post(s, 1, 0).unwrap();
        feed(s, 8, 0, 4, b".", true);
        assert_eq!(ready(s, p).dropped, Some(DropReason::Trailing));
        p.release(|_| {}).unwrap();
        p.post(s, 0, 0).unwrap();
        feed(s, 7, 0, 0, b"lan", false);
        assert_eq!(ready(s, p).bytes, 3);
        p.release(|_| {}).unwrap();
        p.post(s, 1, 4).unwrap();
        feed(s, 8, 0, 3, &[], true);
        assert_eq!(ready(s, p).dropped, Some(DropReason::Empty));
        p.release(|_| {}).unwrap();
        p.post(s, 1, 4).unwrap();
        feed(s, 8, 0, 2, &[1; 97], true);
        assert_eq!(
            ready(s, p).dropped,
            Some(DropReason::Completion(qcom_gsi::Code::Overflow))
        );
        assert!(p.packet().is_err());
    });
}
#[test]
fn discard_releases_ready_partial_and_outstanding_once() {
    downlink([PAGE; 2], |s, g, p| {
        for i in 0..6 {
            p.post(s, usize::from(i >= 2), i).unwrap();
        }
        feed(s, 8, 0, 3, b"unfinished", false);
        more(s, p, 2);
        feed(s, 7, 0, 0, b"ready", true);
        assert_eq!(ready(s, p).bytes, 5);
        assert!(p.discard(|_| {}).is_err());
        s.run(g.reset(s, p.queue_mut())).unwrap();
        let mut ids = Vec::new();
        p.discard(|i| ids.push(i)).unwrap();
        ids.sort_unstable();
        assert_eq!(ids, [0, 1, 2, 3, 4, 5]);
        assert_eq!(p.held(), 0);
        s.run(g.start(s, p.queue_mut())).unwrap();
        p.post(s, 1, 2).unwrap();
        feed(s, 8, 0, 3, b"new", true);
        assert_eq!(ready(s, p).bytes, 3);
    });
}
#[test]
fn aggregate_may_span_multiple_pages_with_explicit_budget() {
    let mut pipes = f::pipes();
    let aggr = Aggregation::receive(4096, Some(1500), 500).unwrap();
    pipes[3].owner = Owner::Ap(Endpoint::downlink(0, true, Some(aggr)));
    let s = f::system(&pipes);
    let (_, mut g) = f::boot(&s, &pipes);
    for limit in [1024, 4096] {
        let mut slots = [Slot::new(); 8];
        let mut q = f::group(&s, s.mmio(), 4, [f::ring(&s, pipes[3], &mut slots)]);
        let mut pages = [Buffer::new(s.alloc(1024, 64))];
        let mode = Mode::Pages { bytes: 1024, limit };
        if limit == 1024 {
            assert!(matches!(
                Pages::new(q, [pipes[3]], &mut pages, [mode]),
                Err(Error::Invalid(Invalid::Aggregation))
            ));
        } else {
            s.run(g.setup(&s, &mut q)).unwrap();
            s.run(g.start(&s, &mut q)).unwrap();
            let mut p = Pages::new(q, [pipes[3]], &mut pages, [mode]).unwrap();
            p.post(&s, 0, 0).unwrap();
            s.run(g.release(&s, p.queue_mut())).unwrap();
            p.discard(|_| {}).unwrap();
        }
    }
}

#[test]
fn missing_earlier_page_sync_is_detected() {
    use probe::{DmaOp, audit};
    downlink([PAGE; 2], |s, _, p| {
        p.post(s, 0, 1).unwrap();
        p.post(s, 0, 7).unwrap();
        feed(s, 7, 0, 0, b"ab", false);
        more(s, p, 1);
        feed(s, 7, 0, 0, b"cd", true);
        assert_eq!(ready(s, p).bytes, 4);
        assert_eq!(p.packet().unwrap().u32_at(0), u32::from_le_bytes(*b"abcd"));
        let mut records = s.records();
        let first = records
            .iter()
            .position(|r| {
                r.record
                    .dma()
                    .is_some_and(|d| d.op == DmaOp::SyncForCpu && d.len == 96)
            })
            .unwrap();
        let addr = records.remove(first).record.dma().unwrap().base.0;
        assert!(
            matches!(audit::sync(&records,f::MAP).publishing(|io|f::publication(io.offset,io.value)).next(),Some(audit::Unsynced::Read{addr:a,..})if a==addr)
        );
    });
}
proptest::proptest! {
    #[test]
    fn arbitrary_tx_extents_join_or_reject_atomically(
        fragments in proptest::collection::vec((0usize..9,0usize..=258,0u16..50),1..8)
    ) {
        uplink(Prefetch::Normal,0,|s,_,tx|{
            let mut used=[false;8];
            let expected=fragments.len()<=6&&fragments.iter().all(|&(slot,start,len)|{
                len>0&&start+usize::from(len)<=256&&slot<8&&!core::mem::replace(&mut used[slot],true)
            });
            let ranges:Vec<_>=fragments.iter().map(|&(slot,start,len)|Fragment::new(slot,start,len)).collect();
            let mut golden=Vec::new();
            if expected{
                for r in &ranges{
                    let bytes=vec![r.slot as u8;usize::from(r.length)];
                    tx.write(r.slot,r.offset,&bytes).unwrap();
                    golden.extend(bytes);
                }
            }
            let mut scratch=[Part::Nop;7];
            assert_eq!(tx.send_gather(s,0,&ranges,&mut scratch).is_ok(),expected);
            assert_eq!(tx.queue().pending(),u32::from(expected));
            if expected{
                assert_eq!(usize::from(tx.poll(s).unwrap().unwrap().fragments),ranges.len());
                s.with_device(|m,_|assert_eq!(m.output.pop_front().unwrap().bytes,golden));
            }
            assert!((0..8).all(|slot|tx.available(slot)));
        });
    }
    #[test]
    fn arbitrary_page_splits_preserve_bytes(
        data in proptest::collection::vec(proptest::num::u8::ANY,1..=192),
        size in 24usize..=96,
        vector in 0u8..=4,
        index in 0usize..192,
    ){
        downlink([PAGE;2],|s,_,p|{
            let n=data.len().div_ceil(size);
            for i in 0..n{p.post(s,1,i).unwrap();}
            for (i,bytes) in data.chunks(size).enumerate(){
                feed(s,8,0,vector,bytes,i+1==n);
                if i+1<n{more(s,p,i);}
            }
            let msg=ready(s,p);
            assert_eq!((msg.pages,msg.bytes),(n,data.len()));
            let packet=p.packet().unwrap();
            let offset=index%data.len();
            let mut got=vec![0;data.len()-offset];
            packet.read_into(offset,&mut got);
            assert_eq!(got,data[offset..]);
            assert_eq!(packet.parts().len(),n);
            p.release(|_|{}).unwrap();
            assert_eq!(p.held(),0);
        });
    }
}
