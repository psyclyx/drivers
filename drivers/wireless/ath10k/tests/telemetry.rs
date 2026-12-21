//! HTT statistics requests across the CE4 command and CE1 event rings.
mod common;
use ath10k::{
    Error, Invalid, Rx, Unsupported,
    htt::{
        Event, Report, Version,
        stats::{Collector, Counter, Elements, Family, Query, Status},
    },
    wmi::{
        Request,
        diag::{Filter, Layout, Packet, PacketLog},
    },
};
use common::{Scratch, assert_clean, operational};
use hw::ByteSource;
use proptest::prelude::*;

const COOKIE: u64 = 0x910a_3c92_4aba_1234;
const EXT: Query = Query::Extended {
    radios: 2,
    family: Family::Scheduler,
    queues: 0x8021,
    cookie: COOKIE,
};

#[test]
fn counts_and_reset_are_independent_and_cookie_survives_two_pages() {
    let (s, mut c, _fw, mut data) = operational();
    let query = Query::Counters {
        upload: Counter::Reorder.bit() | Counter::RxRates.bit(),
        clear: Counter::Remote.bit(),
        history: None,
        cookie: COOKIE,
    };
    data.statistics(&mut c, &s, query).unwrap();
    let mut order = [0; 8];
    let mut rates = [0; 6];
    let mut first = Collector::counter(COOKIE, Counter::Reorder, &mut order);
    let mut second = Collector::counter(COOKIE, Counter::RxRates, &mut rates);
    let mut unrelated = Collector::counter(12, Counter::Reorder, &mut []);
    let mut io = Scratch::new();
    for i in 0..2 {
        let Some(Rx::Htt(b)) = c.poll(&s, &mut io.rx).unwrap() else {
            panic!()
        };
        let mut saw = false;
        data.process(&s, b, |report| {
            let Report::Notice(event) = report else {
                panic!()
            };
            assert!(first.accept(event).unwrap());
            assert!(second.accept(event).unwrap());
            assert!(!unrelated.accept(event).unwrap());
            saw = true;
        })
        .unwrap();
        assert!(saw);
        assert_eq!(first.data().is_some(), i == 1);
    }
    assert_eq!(first.status(), Some(Status::Present));
    assert_eq!(first.data().unwrap(), [1, 0, 100, 1, 1, 100]);
    assert_eq!(second.data().unwrap(), [2, 0, 100, 2, 1, 100]);
    s.with_device(|m, _| assert_eq!(m.data().cleared, 1 << 12));
    assert_clean(&s);
}

#[test]
fn collected_extended_tlv_can_split_between_any_bytes() {
    let (s, mut c, _fw, data) = operational();
    data.statistics(&mut c, &s, EXT).unwrap();
    let mut buf = [0; 12];
    let mut target = Collector::extended(COOKIE, Family::Scheduler, &mut buf);
    let mut rx = Scratch::new();
    for i in 0..2 {
        let Some(Rx::Htt(b)) = c.poll(&s, &mut rx.rx).unwrap() else {
            panic!()
        };
        let event = Event::parse(b).unwrap();
        assert!(target.accept(event).unwrap());
        if i == 0 {
            assert_eq!(target.status(), None);
        } else {
            assert!(target.accept(event).is_err());
        }
    }
    let stream = Elements::parse(target.data().unwrap()).unwrap();
    let mut entries = stream.records();
    let item = entries.next().unwrap();
    assert_eq!((item.tag, item.payload.u32_at(4)), (1, 0x8021));
    assert!(entries.next().is_none());
    assert_clean(&s);
}

#[test]
fn target_errors_unknown_status_bad_final_and_excess_data() {
    let mut bytes = [0u8; 32];
    bytes[0] = 9;
    bytes[4..12].copy_from_slice(&COOKIE.to_le_bytes());
    bytes[12..].copy_from_slice(&[
        32, 0, 2, 0, 1, 2, 0, 0, 0, 0, 4, 0, 3, 4, 5, 6, 224, 0, 0, 0,
    ]);
    let mut dst = [0x87; 5];
    {
        let mut collector = Collector::counter(COOKIE, Counter::Radio, &mut dst);
        assert_eq!(
            collector.accept(Event::parse(&bytes).unwrap()),
            Err(Error::Invalid(Invalid::Space))
        );
        assert_eq!(collector.status(), None);
    }
    assert_eq!(dst, [0x87; 5]);
    for n in 0..bytes.len() {
        assert!(Event::parse(&bytes[..n]).is_err());
    }
    bytes[28] = 0;
    assert!(Event::parse(&bytes).is_err());
    bytes[28] = 224;
    bytes[20] = 4 << 5;
    assert!(Event::parse(&bytes).is_err());
    bytes[20] = 2 << 5;
    let mut dst = [0; 8];
    let mut collector = Collector::counter(COOKIE, Counter::Radio, &mut dst);
    assert!(collector.accept(Event::parse(&bytes).unwrap()).unwrap());
    assert_eq!(collector.status(), Some(Status::Error));
    assert_eq!(collector.data(), None);
    for bad in [
        &[0x1c, 0, 0, 0][..],
        &[0x23, 0, 0, 0, 12, 0, 0, 0],
        &[0x1d, 0, 1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
    ] {
        assert!(Event::parse(bad).is_err());
    }
}

#[test]
fn ppdu_info_with_and_without_radio_headers() {
    let (s, mut c, _fw, data) = operational();
    data.statistics(
        &mut c,
        &s,
        Query::Ppdu {
            radios: 2,
            tags: 1 << 12,
        },
    )
    .unwrap();
    s.with_device(|m, cx| {
        m.tx_information(cx, 2, 11, 0);
        m.tx_information(cx, 1, 37, 123);
    });
    let mut io = Scratch::new();
    let Some(Rx::Htt(bytes)) = c.poll(&s, &mut io.rx).unwrap() else {
        panic!()
    };
    let Event::Ppdu(frame) = Event::parse(bytes).unwrap() else {
        panic!()
    };
    assert_eq!(
        (frame.radio, frame.id, frame.time),
        (Some(1), Some(0x3_0201), Some(123))
    );
    let tx = frame.transmissions().next().unwrap();
    assert_eq!(tx.peer, 37);
    assert_eq!(tx.msdus, [1, 3, 2]);
    assert_eq!(
        (tx.rate, tx.duration, tx.failures, tx.bandwidth),
        (0x86, 400, 1, 2)
    );
    assert!(tx.aggregate && tx.short_guard && !tx.skipped);
    let mut autonomous = vec![0x23, 0, 0, 0];
    autonomous.extend_from_slice(&bytes[16..]);
    let Event::Ppdu(second) = Event::parse(&autonomous).unwrap() else {
        panic!()
    };
    assert_eq!(second.id, None);
    assert_eq!(second.transmissions().next().unwrap(), tx);
    data.statistics(&mut c, &s, Query::Ppdu { radios: 2, tags: 0 })
        .unwrap();
    s.with_device(|m, cx| m.tx_information(cx, 1, 37, 999));
    assert_eq!(c.poll(&s, &mut io.rx).unwrap(), None);
    assert_clean(&s);
}

#[test]
fn packet_log_can_travel_in_htt() {
    let (s, mut c, fw, _data) = operational();
    let mut owner = fw.management().unwrap();
    let mut io = Scratch::new();
    let enable = Request::HttLog(PacketLog {
        radio: 0,
        filter: Filter::TX,
    });
    s.run(owner.issue(&mut c, &s, enable, &mut io.workspace(), |_| Ok(())))
        .unwrap();
    let bytes = [3, 0, 0, 0, 1, 0, 3, 0, 1, 0, 0, 0, 9, 8, 7];
    s.with_device(|m, cx| m.packet_log(cx, 2, &bytes));
    let mut records = 0;
    while let Some(msg) = c.poll(&s, &mut io.rx).unwrap() {
        if let Rx::Htt(b) = msg {
            let Event::Log(log) = Event::parse(b).unwrap() else {
                panic!()
            };
            assert_eq!(
                Packet::parse(log.bytes, Layout::Legacy).unwrap().payload,
                [9, 8, 7]
            );
            records += 1;
        }
    }
    assert_eq!(records, 1);
    assert_clean(&s);
}

#[test]
fn wire_lengths_and_firmware_revisions() {
    let v = |minor| Version { major: 3, minor };
    let mut bytes = [0xff; 32];
    assert_eq!(
        EXT.encode(v(35), &mut bytes),
        Err(Error::Unsupported(Unsupported::Version))
    );
    assert_eq!(EXT.encode(v(36), &mut bytes).unwrap(), 32);
    assert_eq!(bytes.u64_at(24), COOKIE);
    let q = Query::Ppdu {
        radios: 2,
        tags: 0x1234,
    };
    assert_eq!(
        q.encode(v(41), &mut bytes),
        Err(Error::Unsupported(Unsupported::Version))
    );
    assert_eq!(q.encode(v(42), &mut bytes).unwrap(), 4);
    assert_eq!(bytes.u32_at(0), 0x1234_0211);
    assert!(
        Query::Counters {
            upload: 0,
            clear: 0,
            history: None,
            cookie: 0
        }
        .encode(v(52), &mut bytes)
        .is_err()
    );
}

proptest! {
    #[test]
    fn independent_upload_clear_and_cookie_fields(upload in any::<u16>(),clear in any::<u16>(),cfg in any::<[u8;3]>(),cookie in any::<u64>()){
        let mut b=[0xff;32];
        let request=Query::Counters{upload,clear,history:Some(cfg),cookie};
        prop_assert_eq!(request.encode(Version{major:3,minor:0},&mut b).unwrap(),20);
        prop_assert_eq!(b.u32_at(0),3|u32::from(upload)<<8);
        prop_assert_eq!(b.u32_at(4),u32::from(clear)<<8);
        prop_assert_eq!(&b[8..11],cfg);
        prop_assert_eq!(b[11],3);
        prop_assert_eq!(b.u64_at(12),cookie);
    }
}
