//! Power Delivery header, extended transfer and contract tests.
use proptest::prelude::*;
use usb_pd::{
    Completion, Error, Header, Message, Revision, Roles, Sequence, Sop, control, data,
    extended::{Assembly, CHUNK, MAX_DATA},
    power::{Draw, Offer, Request},
};

fn header(kind: u8, source: bool) -> Header {
    Header {
        kind,
        id: 0,
        roles: Roles {
            source,
            host: source,
            revision: Revision::R3,
        },
    }
}
fn req(position: u8, draw: Draw) -> Request {
    Request {
        draw,
        position,
        usb: true,
        no_suspend: true,
        mismatch: false,
    }
}
fn caps() -> Message {
    Message::data(
        header(data::SOURCE_CAP, true),
        &[
            0x2601_912c,
            (2 << 30) | (240 << 20) | (100 << 10) | 0xc8,
            (1 << 30) | (240 << 20) | (100 << 10) | 0x50,
            (3 << 30) | (110 << 17) | (33 << 8) | 0x3c,
        ],
    )
    .unwrap()
}
#[test]
fn contracts() {
    let c = caps();
    assert_eq!(&c.bytes()[..6], &[0xa1, 0x41, 0x2c, 0x91, 0x01, 0x26]);
    let cases = [
        (
            Offer::Fixed {
                mv: 5000,
                ma: 3000,
                flags: 0x2600_0000,
            },
            Draw::Current(1500, 3000),
            (150 << 10) | 0x12c,
        ),
        (
            Offer::Variable {
                min: 5000,
                max: 12000,
                ma: 2000,
            },
            Draw::Current(2000, 2000),
            (200 << 10) | 0xc8,
        ),
        (
            Offer::Battery {
                min: 5000,
                max: 12000,
                mw: 20000,
            },
            Draw::Power(5000, 20000),
            (20 << 10) | 0x50,
        ),
        (
            Offer::Pps {
                min: 3300,
                max: 11000,
                ma: 3000,
                limited: false,
            },
            Draw::Pps(9020, 1750),
            (451 << 9) | 0x23,
        ),
    ];
    for (index, (offer, draw, bits)) in cases.into_iter().enumerate() {
        let pos = index as u8 + 1;
        assert_eq!(c.offer(pos), Ok(offer));
        assert_eq!(c.object(index), Some(offer.encode().unwrap()));
        let r = req(pos, draw);
        let packet = c.request(header(data::REQUEST, false), r).unwrap();
        assert_eq!(
            packet.object(0),
            Some((u32::from(pos) << 28) | 0x0300_0000 | bits)
        );
        assert_eq!(Request::parse(packet.object(0).unwrap(), &c), Ok(r));
        for flag in [1 << 31, 1 << 27, 1 << 20] {
            assert!(Request::parse(packet.object(0).unwrap() | flag, &c).is_err());
        }
    }
}
#[test]
fn limits() {
    let c = caps();
    let sink = header(data::REQUEST, false);
    for r in [
        req(0, Draw::Current(1000, 3000)),
        req(5, Draw::Current(1000, 3000)),
        req(1, Draw::Current(3010, 3010)),
        req(2, Draw::Current(1010, 1000)),
        req(3, Draw::Power(1000, 20250)),
        req(3, Draw::Current(100, 100)),
        req(4, Draw::Pps(9001, 1000)),
        req(4, Draw::Pps(3280, 1000)),
        req(4, Draw::Pps(11020, 1000)),
        req(4, Draw::Pps(9000, 3050)),
        req(4, Draw::Pps(9000, 2999)),
        req(4, Draw::Pps(9000, 0)),
    ] {
        assert!(c.request(sink, r).is_err());
    }
    let mut old = sink;
    old.roles.revision = Revision::R2;
    assert!(c.request(old, req(4, Draw::Pps(9000, 1000))).is_err());
    assert!(c.request(old, req(1, Draw::Current(500, 500))).is_ok());
    assert!(
        c.request(header(data::REQUEST, true), req(1, Draw::Current(500, 500)))
            .is_err()
    );
    assert!(Offer::decode(c.object(3).unwrap() | 0x1000_0000).is_err());
    for value in [0, 0x8000_0001, 0xc001_0001, u32::MAX] {
        assert!(Offer::decode(value).is_err());
    }
}
#[test]
fn duplicate_and_reset() {
    let mut a = Sequence::default();
    let packet = Message::control(header(control::ACCEPT, true)).unwrap();
    assert!(a.accept(&packet));
    assert!(!a.accept(&packet));
    assert!(!a.accept(&Message::control(header(control::GOOD_CRC, true)).unwrap()));
    for i in 0..25 {
        a.complete(Completion::Failed);
        a.complete(Completion::Discarded);
        assert_eq!(a.id(), i % 8);
        a.complete(Completion::Sent);
    }
    let reset = Message::control(header(control::SOFT_RESET, true)).unwrap();
    assert!(a.accept(&reset));
    assert!(a.accept(&reset));
    assert_eq!(a.id(), 0);
    assert!(a.accept(&packet));
}
#[test]
fn malformed() {
    let h = header(1, true);
    for bytes in [
        &[][..],
        &[1],
        &[1, 0x10],
        &[0, 0],
        &[0xc1, 0],
        &[1, 0x90, 1, 0, 0, 0],
        &[0x81, 0x90, 3, 0x80, 0, 0],
        &[0x81, 0x90, 1, 0x84, 0, 0],
        &[0x81, 0x90, 27, 0, 0, 0],
    ] {
        assert!(Message::parse(bytes).is_err());
    }
    assert!(Message::data(h, &[0; 8]).is_err());
    assert!(Message::data(h, &[]).is_err());
    let m = Message::parse(&[0x81, 0x90, 2, 0, 1, 2]).unwrap();
    assert_eq!(m.chunk().unwrap().data, &[1, 2]);
    assert_eq!(m.object(0), None);
    for tag in 0..5 {
        assert_eq!(Sop::decode(tag).unwrap().bit(), 1 << tag);
    }
    assert_eq!(Sop::decode(5), Err(Error::Target));
}
#[test]
fn reassembly() {
    let h = header(1, true);
    let src = [13; MAX_DATA];
    let mut buf = [0; MAX_DATA];
    let mut a = Assembly::new(&mut buf);
    for index in 0..10 {
        let mut h = h;
        h.id = index % 8;
        let request = Message::request_chunk(h, index).unwrap();
        assert!(
            Message::parse(request.bytes())
                .unwrap()
                .chunk()
                .unwrap()
                .request
        );
        assert_eq!(a.push(&request), Err(Error::Chunk));
        let packet = Message::extended(h, &src, index).unwrap();
        assert_eq!(packet.bytes().len(), 30);
        assert_eq!(
            a.push(&packet).unwrap(),
            if index == 9 { Some(&src[..]) } else { None }
        );
    }
    assert_eq!(a.next_index(), None);
    assert!(a.push(&Message::extended(h, &src, 1).unwrap()).is_err());
    assert!(Message::extended(h, &src, 10).is_err());
    assert!(Message::extended(h, &[0; 261], 0).is_err());
    assert!(Message::request_chunk(h, 10).is_err());
    let first = Message::extended(h, &src, 0).unwrap();
    assert_eq!(a.push(&first), Ok(None));
    assert!(
        a.push(&Message::extended(header(2, true), &src, 1).unwrap())
            .is_err()
    );
    assert_eq!(a.next_index(), Some(1));
    a.reset();
    assert_eq!(a.next_index(), None);
    assert!(Assembly::new(&mut [0; 259]).push(&first).is_err());
}
proptest! {
    #[test]
    fn packet(id in 0u8..8, kind in 1u8..32, source:bool, objects in prop::collection::vec(any::<u32>(),1..=7)){
        let mut h=header(kind,source);h.id=id;
        let m=Message::data(h,&objects).unwrap();
        prop_assert_eq!(m.bytes().len(),2+objects.len()*4);
        prop_assert_eq!(Message::parse(m.bytes()),Ok(m));
        for (i,v) in objects.iter().enumerate(){prop_assert_eq!(m.object(i),Some(*v));}
        prop_assert_eq!(m.object(objects.len()),None);
    }
    #[test]
    fn partial(src in prop::collection::vec(any::<u8>(),1..=MAX_DATA)){
        let h=header(1,false);
        let mut dst=[0;MAX_DATA];
        let mut assembly=Assembly::new(&mut dst);
        let count=src.len().div_ceil(CHUNK);
        for i in 0..count{
            let msg=Message::extended(h,&src,i as u8).unwrap();
            let recv=Message::parse(msg.bytes()).unwrap();
            let done=assembly.push(&recv).unwrap();
            prop_assert_eq!(done,(i+1==count).then_some(&src[..]));
        }
    }
    #[test]
    fn pdo(word:u32){
        if let Ok(offer)=Offer::decode(word){prop_assert_eq!(offer.encode(),Ok(word));}
    }
    #[test]
    fn pps(v in 0u32..800,i in 0u32..130){
        let c=caps();
        let r=req(4,Draw::Pps(v*20,i*50));
        let result=c.request(header(data::REQUEST,false),r);
        prop_assert_eq!(result.is_ok(),(165..=550).contains(&v)&&(1..=60).contains(&i));
        if let Ok(m)=result{prop_assert_eq!(Request::parse(m.object(0).unwrap(),&c),Ok(r));}
    }
}
