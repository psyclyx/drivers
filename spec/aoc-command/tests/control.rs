//! Linux control ABI, independent byte vectors and malformed replies.
use aoc_command::{
    Header,
    control::{Core, Error, Format, MAX, Query, Region, Reply, Request, Source, Transition},
};
use proptest::prelude::*;

const REGION: Region = Region {
    handle: 0x20_1234,
    base: 0x8060_0000,
    size: 0x3000,
};
const MAP: Request = Request::Map {
    region: REGION,
    mapped: true,
};

#[test]
fn packed_mapping_and_signed_ack() {
    let mut b = [0x42; 26];
    assert_eq!(MAP.encode(7, &mut b), Ok(25));
    assert_eq!(
        b,
        [
            0, 7, 25, 0, 212, 0, 0, 0, 0, 0, 0, 0, 0x34, 0x12, 0x20, 0, 0, 0, 0x60, 0x80, 0, 0x30,
            0, 0, 1, 0x42
        ]
    );
    let full = &mut b[..25];
    assert_eq!(Request::parse(full), Ok((MAP, 7)));
    assert_eq!(MAP.reply(7, full), Ok(Reply::Ack));
    assert_eq!(MAP.reply(6, full), Err(Error::Mismatch));
    for i in [8, 12, 16, 23, 24] {
        full[i] ^= 1;
        assert_eq!(MAP.reply(7, full), Err(Error::Mismatch));
        full[i] ^= 1;
    }
    full[24] = 2;
    assert!(Request::parse(full).is_err());
    full[24] = 1;
    full[6..8].copy_from_slice(&(-300i16).to_le_bytes());
    assert_eq!(MAP.reply(7, full), Ok(Reply::Rejected(-300)));
    assert_eq!(MAP.reply(7, &[0, 7, 8, 0, 212, 0, 0, 0]), Ok(Reply::Ack));
    assert_eq!(
        MAP.reply(7, &[0, 7, 8, 0, 212, 0, 0, 128]),
        Ok(Reply::Rejected(i16::MIN))
    );
    for n in 0..25 {
        assert!(Request::parse(&full[..n]).is_err());
        assert!(MAP.reply(7, &full[..n]).is_err());
    }
}
#[test]
fn one_way_headers() {
    for (i, t) in [
        Transition::Sleep,
        Transition::Wake,
        Transition::EnterSicd,
        Transition::ExitSicd,
    ]
    .into_iter()
    .enumerate()
    {
        let r = Request::Transition(t);
        let mut b = [0xff; 9];
        assert_eq!(r.encode(255, &mut b), Ok(9));
        assert_eq!(b, [4, 255, 9, 0, 213, 0, 0, 0, i as u8]);
        assert_eq!(Request::parse(&b), Ok((r, 255)));
        assert!(r.reply(255, &b).is_err());
        b[0] = 0;
        assert!(Request::parse(&b).is_err());
        assert!(!r.waits());
    }
    let r = Request::Select(Source::Display);
    let mut b = [0; 9];
    r.encode(1, &mut b).unwrap();
    assert_eq!(b, [0, 1, 9, 0, 210, 0, 0, 0, 2]);
    assert!(!r.waits());
    b[8] = 3;
    assert!(Request::parse(&b).is_err());
}
#[test]
fn query_metadata() {
    let mut b = [0xff; MAX];
    let version = Request::Query(Query::Version(Core::Hf));
    assert_eq!(version.encode(0, &mut b), Ok(140));
    assert_eq!(b[..12], [0, 0, 140, 0, 6, 0, 0, 0, 3, 0, 0, 0]);
    assert_eq!(b[12..], [0; 128]);
    b[12..76].fill(0xfe);
    b[76..].fill(3);
    assert_eq!(
        version.reply(0, &b),
        Ok(Reply::Version {
            version: [0xfe; 64],
            link_time: [3; 64]
        })
    );
    let total = Request::Query(Query::Total);
    let n = total.encode(2, &mut b).unwrap();
    for count in [-1i32, 257, i32::MAX] {
        b[12..16].copy_from_slice(&count.to_le_bytes());
        assert_eq!(total.reply(2, &b[..n]), Err(Error::Format));
    }
    b[12..16].copy_from_slice(&256i32.to_le_bytes());
    assert_eq!(total.reply(2, &b[..n]), Ok(Reply::Total(256)));
    let info = Request::Query(Query::Info(255));
    let n = info.encode(4, &mut b).unwrap();
    assert_eq!(b[8..16], [0, 0, 0, 0, 255, 0, 0, 0]);
    b[16..24].copy_from_slice(b"counter\x01");
    assert_eq!(
        info.reply(4, &b[..n]),
        Ok(Reply::Info {
            name: *b"counter",
            format: Format::Transfer
        })
    );
    b[23] = 2;
    assert_eq!(info.reply(4, &b[..n]), Err(Error::Format));
    let freq = Request::Query(Query::Frequency(Source::Oscillator));
    let n = freq.encode(5, &mut b).unwrap();
    assert_eq!(b[..n], [0, 5, 13, 0, 211, 0, 0, 0, 0, 0, 0, 0, 1]);
    b[8..12].copy_from_slice(&u32::MAX.to_le_bytes());
    assert_eq!(freq.reply(5, &b[..n]), Ok(Reply::Frequency(u32::MAX)));
    b[12] = 2;
    assert_eq!(freq.reply(5, &b[..n]), Err(Error::Mismatch));
}
proptest! {
    #[test]
    fn counters(i in any::<u8>(), words in any::<[u64;4]>()) {
        let [a,b,c,d]=words;
        for (q,response) in [
            (Query::Timed(i),Reply::Timed{count:a,time:b,enter:c,exit:d}),
            (Query::Transfer(i),Reply::Transfer{count:a,failed:b,tx:c,rx:d}),
        ] {
            let r=Request::Query(q);
            let mut bytes=[0;48];
            r.encode(i,&mut bytes).unwrap();
            prop_assert_eq!(Request::parse(&bytes),Ok((r,i)));
            for (dst,w) in bytes[16..].as_chunks_mut::<8>().0.iter_mut().zip(words){*dst=w.to_le_bytes();}
            prop_assert_eq!(r.reply(i,&bytes),Ok(response));
            bytes[12]=i.wrapping_add(1);
            prop_assert_eq!(r.reply(i,&bytes),Err(Error::Mismatch));
        }
    }
    #[test]
    fn arbitrary(mut b in prop::collection::vec(any::<u8>(),0..=MAX+1), id in prop_oneof![6u16..=11,210u16..=214]) {
        if (8..=MAX).contains(&b.len()){
            let len=b.len();
            Header::command(18,id,len-8).unwrap().write(&mut b).unwrap();
        }
        if let Ok((req,counter))=Request::parse(&b){
            let mut bytes=[0;MAX];
            let len=req.encode(counter,&mut bytes).unwrap();
            prop_assert_eq!(&bytes[..len],b.as_slice());
        }
        let _=MAP.reply(18,&b);
    }
}
