//! Packet ownership, coalescing, status parsing and tagged drains.
mod common;
use common::{deliver, pending, stop};
use hw::ByteSource;
use ipa::status::{Format, Packet, Summary};
use qcom_gsi::{Code, Slot};
use qcom_ipa::{Buffer, Data, Endpoint, Error, Fault, Invalid, Owner, Wait, endpoint::Aggregation};
use qcom_ipa_model::fixture::{self as f, CMD, COAL, DOWN, LAN, UP};

#[test]
fn transmit_writes_batch_wrap_and_abandon() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut slots = [Slot::new(); 4];
    let mut queue = f::group(&s, s.mmio(), 7, [f::ring(&s, pipes[2], &mut slots)]);
    s.run(g.setup(&s, &mut queue)).unwrap();
    s.run(g.start(&s, &mut queue)).unwrap();
    let mut pool: [_; 4] = core::array::from_fn(|_| Buffer::new(s.alloc(256, 64)));
    let mut tx = Data::new(queue, [pipes[2]], &mut pool).unwrap();
    assert_eq!(tx.post(&s, 0, 0), Err(Invalid::Direction.into()));
    assert_eq!(tx.write(1, 255, b"too long"), Err(Invalid::Capacity.into()));
    assert_eq!(tx.write(1, usize::MAX, &[]), Err(Invalid::Capacity.into()));
    assert_eq!(tx.write(4, 0, &[]), Err(Invalid::Slot.into()));
    assert_eq!(tx.stage(1, 0, 1, true), Err(Invalid::Channel.into()));
    assert_eq!(tx.stage(0, 0, 0, true), Err(Invalid::Capacity.into()));
    for cycle in 0..15 {
        for i in 0..3 {
            tx.write(i, 0, &[cycle, i as u8]).unwrap();
            tx.write(i, 2, b"data").unwrap();
            tx.stage(0, i, 6, i == 2).unwrap();
            assert!(!tx.available(i));
            assert_eq!(tx.send(&s, 0, i, b"new"), Err(Invalid::Busy.into()));
        }
        assert!(tx.stage(0, 3, 6, true).is_err());
        assert!(tx.available(3));
        assert_eq!(tx.poll(&s), Ok(None));
        assert!(tx.publish(&s, 0).unwrap());
        assert!(!tx.publish(&s, 0).unwrap());
        for i in 0..3 {
            let done = tx.poll(&s).unwrap().unwrap();
            assert_eq!(
                (
                    done.lane,
                    done.endpoint,
                    done.slot,
                    done.length,
                    done.code,
                    done.vector
                ),
                (0, UP, i, 6, Code::End, None)
            );
            assert!(tx.available(i));
            assert!(tx.frame(i).is_err());
            s.with_device(|m, _| {
                let out = m.output.pop_front().unwrap();
                assert_eq!(out.source, UP);
                assert_eq!(out.bytes, [cycle, i as u8, b'd', b'a', b't', b'a']);
            });
        }
    }
    s.with_device(|m, _| m.gsi.defer = true);
    tx.send(&s, 0, 3, b"pending").unwrap();
    tx.stage(0, 2, 5, false).unwrap();
    assert_eq!(tx.cancelled(), Ok(None));
    s.run(g.release(&s, tx.queue_mut())).unwrap();
    assert_eq!(tx.cancelled(), Ok(Some(3)));
    assert_eq!(tx.cancelled(), Ok(Some(2)));
    assert_eq!(tx.cancelled(), Ok(None));
    assert!(tx.available(3));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn ordinary_and_out_of_order_coalesced_receives() {
    let mut pipes = f::pipes();
    let a = Aggregation::receive(4096, Some(1500), 500).unwrap();
    pipes[3].owner = Owner::Ap(Endpoint::downlink(0, true, Some(a)));
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut a_slots = [Slot::new(); 8];
    let mut b_slots = [Slot::new(); 8];
    let mut queue = f::group(
        &s,
        s.mmio(),
        4,
        [
            f::ring(&s, pipes[3], &mut a_slots),
            f::ring(&s, pipes[4], &mut b_slots),
        ],
    );
    s.run(g.setup(&s, &mut queue)).unwrap();
    s.run(g.start(&s, &mut queue)).unwrap();
    let mut pool: [_; 5] = core::array::from_fn(|_| Buffer::new(s.alloc(4096, 64)));
    let mut rx = Data::new(queue, [pipes[3], pipes[4]], &mut pool).unwrap();
    assert_eq!(rx.send(&s, 0, 0, b"bad"), Err(Invalid::Direction.into()));
    assert_eq!(rx.stage(0, 0, 3547, true), Err(Invalid::Aggregation.into()));
    rx.stage(0, 0, 3548, true).unwrap();
    rx.publish(&s, 0).unwrap();
    for slot in 1..=3 {
        rx.post(&s, 1, slot).unwrap();
    }
    rx.stage(1, 4, 3, true).unwrap();
    rx.publish(&s, 1).unwrap();
    s.with_device(|m, cx| {
        assert!(m.gsi.deliver(cx, pipes[4].channel, 2, b"third", 3));
        assert!(m.raw(cx, DOWN, b"normal"));
        assert!(m.gsi.deliver(cx, pipes[4].channel, 1, b"second", 1));
        assert!(m.raw(cx, COAL, b"first"));
        assert!(m.raw(cx, COAL, b"overrun"));
    });
    for (slot, lane, vec, payload) in [
        (3, 1, Some(3), &b"third"[..]),
        (0, 0, None, b"normal"),
        (2, 1, Some(1), b"second"),
        (1, 1, Some(0), b"first"),
    ] {
        let done = rx.poll(&s).unwrap().unwrap();
        assert_eq!(
            (done.lane, done.endpoint, done.slot, done.vector),
            (lane, pipes[3 + lane].id, slot, vec)
        );
        let frame = rx.frame(done.slot).unwrap();
        assert_eq!(frame.len(), payload.len());
        let mut bytes = [0; 6];
        frame.read_into(0, &mut bytes[..frame.len()]);
        assert_eq!(&bytes[..frame.len()], payload);
        assert!(frame.slice(usize::MAX, 1).is_none());
        assert!(frame.slice(0, frame.len() + 1).is_none());
    }
    let done = rx.poll(&s).unwrap().unwrap();
    assert_eq!((done.slot, done.length, done.code), (4, 3, Code::Overflow));
    assert!(rx.frame(done.slot).is_err());
    rx.post(&s, 0, 0).unwrap();
    assert!(rx.frame(0).is_err());
    s.run(g.release(&s, rx.queue_mut())).unwrap();
    assert_eq!(rx.cancelled(), Ok(Some(0)));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

fn record(source: u8, dest: u8, tag: Option<u64>, payload: &[u8]) -> Vec<u8> {
    let mut bytes = Packet::new(source, dest, payload.len() as u16, tag)
        .unwrap()
        .bytes()
        .to_vec();
    if dest == LAN {
        bytes.extend_from_slice(payload);
        bytes.resize(bytes.len().next_multiple_of(4), 0);
    }
    bytes
}

#[test]
fn aggregated_lan_records_strip_padding_and_trailer_and_stop_on_truncation() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let mut bytes = record(UP, LAN, None, b"hello");
    bytes.extend_from_slice(b"trailer1");
    bytes.extend_from_slice(&record(CMD, DOWN, Some(54), b"elsewhere"));
    bytes.extend_from_slice(&record(CMD, LAN, Some(55), b"1234"));
    bytes.extend_from_slice(b"trailer2");
    bytes.extend_from_slice(&record(UP, LAN, None, b"missing"));
    s.with_device(|m, cx| assert!(m.raw(cx, LAN, &bytes)));
    let done = lan.poll(&s).unwrap().unwrap();
    let mut records = lan.frame(done.slot).unwrap().records(Format {
        endpoint: LAN,
        alignment: 4,
        trailer: true,
    });
    let first = records.next().unwrap().unwrap();
    assert!(first.status.deliver(LAN));
    assert_eq!(first.packet.len(), 5);
    assert_eq!(
        first.packet.slice(1, 2).unwrap().u16_at(0),
        u16::from_le_bytes(*b"el")
    );
    assert_eq!(first.trailer.u64_at(0), u64::from_le_bytes(*b"trailer1"));
    let second = records.next().unwrap().unwrap();
    assert!(second.packet.is_empty());
    assert!(second.trailer.is_empty());
    let third = records.next().unwrap().unwrap();
    assert_eq!(third.status.tag(), Some((CMD, 55)));
    assert_eq!(third.trailer.u64_at(0), u64::from_le_bytes(*b"trailer2"));
    assert_eq!(records.next().unwrap().err(), Some(Fault::Report.into()));
    assert!(records.next().is_none());
    lan.post(&s, 0, done.slot).unwrap();
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn drain_must_match_tag_source_destination_and_success_after_timeout() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    let tag = 0x1234_5678_9abc;
    let mut bad = Packet::new(CMD, LAN, 8, Some(tag)).unwrap();
    bad.summary = bad.summary.with(Summary::EXCEPTION, 4);
    let mut bytes = bad.bytes().to_vec();
    bytes.extend_from_slice(&[0; 8]);
    bytes.extend_from_slice(&record(CMD, DOWN, Some(tag), b""));
    bytes.extend_from_slice(&record(UP, LAN, Some(tag), b"another"));
    bytes.extend_from_slice(&record(CMD, LAN, Some(1), b"old"));
    bytes.extend_from_slice(&record(CMD, LAN, Some(tag), b"short"));
    let mut count = 0;
    s.with_device(|m, cx| {
        m.inject(qcom_ipa_model::Fault::LoseTag(true));
        assert!(m.raw(cx, LAN, &bytes));
    });
    assert!(matches!(
        s.run(c.drain(&s, &mut cmd, &mut lan, tag, |_| count += 1)),
        Err(Error::Timeout {
            waiting_for: Wait::Pipeline,
            ..
        })
    ));
    assert_eq!(count, 5);
    assert_eq!(c.draining(), Some(tag));
    assert_eq!(
        s.run(c.drain(&s, &mut cmd, &mut lan, tag + 1, |_| {})),
        Err(Invalid::Busy.into())
    );
    assert!(s.run(c.quiesce(&s)).is_err());
    s.with_device(|m, cx| assert!(m.raw(cx, LAN, &[1, 2])));
    assert_eq!(
        s.run(c.drain(&s, &mut cmd, &mut lan, tag, |_| {})),
        Err(Fault::Report.into())
    );
    assert_eq!(c.draining(), Some(tag));
    s.with_device(|m, cx| assert!(m.receive(cx, CMD, LAN, &[0; 8], Some(tag), None)));
    s.run(c.drain(&s, &mut cmd, &mut lan, tag, |_| {})).unwrap();
    assert_eq!(c.draining(), None);
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}

#[test]
fn cancellation_preserves_tag_until_both_dma_completions() {
    let pipes = f::pipes();
    let s = f::system(&pipes);
    let (mut c, mut g) = f::boot(&s, &pipes);
    let mut slots = [Slot::new(); 16];
    let mut cmd = f::initialize(&s, &mut c, &mut g, &mut slots);
    let mut slots = [Slot::new(); 8];
    let mut pool = [Buffer::new(s.alloc(512, 64))];
    let mut lan = f::start(&s, &mut c, &mut g, &mut slots, &mut pool);
    s.with_device(|m, _| m.gsi.defer = true);
    pending(c.drain(&s, &mut cmd, &mut lan, 44, |_| {}));
    assert_eq!(c.draining(), Some(44));
    assert!(cmd.pending());
    deliver(&s, 1);
    pending(c.drain(&s, &mut cmd, &mut lan, 44, |_| {}));
    assert!(cmd.pending());
    deliver(&s, 0);
    s.run(c.drain(&s, &mut cmd, &mut lan, 44, |_| {})).unwrap();
    assert_eq!(c.draining(), None);
    s.with_device(|m, _| assert!(m.gsi.deferred.is_empty()));
    stop(&s, &mut c, &mut g, &mut cmd, &mut lan);
}
