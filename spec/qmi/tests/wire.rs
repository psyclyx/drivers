//! Message vectors, schema enforcement and arbitrary field boundaries.
use proptest::prelude::*;
use qmi::{
    Builder, Error, HEADER, Header, Kind, MAX_PAYLOAD, Message, Status, Tlvs, Transactions, code,
};

#[test]
fn typed_fields_and_peer_correlations() {
    let raw = [
        0, 0x56, 0x34, 0x21, 0, 11, 0, 1, 1, 0, 5, 0x10, 4, 0, 0x78, 0x56, 0x34, 0x12,
    ];
    let request = Message::parse(&raw).unwrap();
    assert_eq!(request.header, Header::request(0x3456, 0x21));
    request.validate(&[1], &[0x10]).unwrap();
    assert_eq!(request.u8(1), Ok(5));
    assert_eq!(request.u32(0x10), Ok(0x1234_5678));
    assert_eq!(request.get(0x11), Ok(None));
    assert_eq!(request.u8(0x11), Err(Error::Missing(0x11)));
    assert_eq!(request.u16(1), Err(Error::Width(1)));
    let mut b = [0; 16];
    let mut w = Builder::new(&mut b, request.header.response()).unwrap();
    w.status(Status::failure(code::NOT_SUPPORTED)).unwrap();
    let n = w.finish().unwrap();
    assert_eq!(b[..n], [2, 0x56, 0x34, 0x21, 0, 7, 0, 2, 4, 0, 1, 0, 94, 0]);
    let msg = Message::parse(&b[..n]).unwrap();
    assert!(msg.header.matches(request.header));
    assert!(!msg.header.matches(msg.header));
    assert!(!msg.header.matches(Header::request(0, 0x21)));
    assert!(!msg.status().unwrap().is_ok());
}
#[test]
fn mandatory_optional_and_ambiguous_fields() {
    let mut b = [0; 48];
    let mut w = Builder::new(&mut b, Header::request(0, 7)).unwrap();
    w.bytes(0x11, &[]).unwrap();
    w.u8(1, 2).unwrap();
    w.u16(0xff, 4).unwrap();
    w.u16(0xff, 9).unwrap();
    let n = w.finish().unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.bytes(0x11), Ok(&[][..]));
    assert_eq!(msg.validate(&[2], &[1]), Err(Error::Missing(2)));
    assert_eq!(msg.validate(&[], &[]), Err(Error::Unknown(1)));
    assert_eq!(msg.validate(&[1], &[]), Ok(()));
    assert_eq!(msg.validate(&[1], &[0xff]), Err(Error::Duplicate(0xff)));
    assert_eq!(msg.get(0xff), Err(Error::Duplicate(0xff)));
    assert_eq!(msg.last(0xff), Ok(Some(&[9, 0][..])));
    assert_eq!(msg.last(0x12), Ok(None));
    assert_eq!(msg.tlvs().count(), 4);
}
#[test]
fn malformed_frames_are_rejected() {
    assert_eq!(Message::parse(&[]), Err(Error::Short));
    assert_eq!(Message::parse(&[8; 7]), Err(Error::Type(8)));
    assert_eq!(Message::parse(&[0, 0, 0, 0, 0, 1, 0]), Err(Error::Length));
    assert_eq!(Message::parse(&[0; 8]), Err(Error::Length));
    for bytes in [&[1u8][..], &[1, 0], &[1, 1, 0], &[1, 255, 255, 9]] {
        let mut b = [0; 32];
        let n = Header::indication(0).encode(&mut b, bytes).unwrap();
        assert_eq!(Message::parse(&b[..n]), Err(Error::Field));
        let mut tlvs = Tlvs::new(bytes);
        assert_eq!(tlvs.next(), Some(Err(Error::Field)));
        assert_eq!(tlvs.next(), None);
    }
}
#[test]
fn failed_append_preserves_bytes() {
    let mut dst = [0xcc; 16];
    let mut w = Builder::new(&mut dst, Header::request(1, 2)).unwrap();
    w.i16(1, -2).unwrap();
    assert_eq!(w.remaining(), 4);
    assert_eq!(w.u64(2, 0), Err(Error::Space));
    assert_eq!(w.reserve(2, usize::MAX), Err(Error::Length));
    let n = w.finish().unwrap();
    assert_eq!(dst[n..], [0xcc; 4]);
    assert_eq!(Message::parse(&dst[..n]).unwrap().i16(1), Ok(-2));
    assert!(Builder::new(&mut [0; 6], Header::indication(9)).is_err());
    assert_eq!(
        Header::indication(2).write(&mut dst, MAX_PAYLOAD + 1),
        Err(Error::Length)
    );
}
#[test]
fn maximum_payload() {
    let mut dst = vec![0; HEADER + MAX_PAYLOAD + 8];
    let mut w = Builder::new(&mut dst, Header::indication(9)).unwrap();
    w.reserve(0x20, MAX_PAYLOAD - 3).unwrap().fill(0xff);
    assert_eq!(w.remaining(), 0);
    assert_eq!(w.bytes(0x21, &[]), Err(Error::Length));
    let n = w.finish().unwrap();
    assert_eq!(n, HEADER + MAX_PAYLOAD);
    let p = Message::parse(&dst[..n]).unwrap();
    assert_eq!(p.bytes(0x20).unwrap().len(), MAX_PAYLOAD - 3);
}
#[test]
fn indication_transaction_numbering() {
    let mut ids = Transactions::new();
    assert_eq!(ids.last(), 0);
    assert_eq!(ids.request(10), Header::request(1, 10));
    assert_eq!(
        ids.indication(9),
        Header {
            kind: Kind::Indication,
            transaction: 2,
            id: 9
        }
    );
    assert_eq!(ids.last(), 2);
}
proptest! {
    #[test]
    fn signed_and_unsigned_fields(tx in any::<u16>(),id in any::<u16>(),v in any::<i32>(),a in any::<u64>(),z in any::<i64>()){
        let mut buf=[0;64];
        let h=Header::request(tx,id);
        let mut b=Builder::new(&mut buf,h).unwrap();
        b.i32(1,v).unwrap();
        b.u64(2,a).unwrap();
        b.i64(3,z).unwrap();
        let n=b.finish().unwrap();
        let m=Message::parse(&buf[..n]).unwrap();
        prop_assert_eq!(m.header,h);
        prop_assert_eq!(m.i32(1),Ok(v));
        prop_assert_eq!(m.u64(2),Ok(a));
        prop_assert_eq!(m.i64(3),Ok(z));
    }
    #[test]
    fn arbitrary_tlvs(payload in prop::collection::vec(any::<u8>(),0..200)){
        let mut buf=[0;256];
        let n=Header::indication(7).encode(&mut buf,&payload).unwrap();
        let msg=Message::parse(&buf[..n]);
        let fields:Result<Vec<_>,_>=Tlvs::new(&payload).collect();
        prop_assert_eq!(msg.is_ok(),fields.is_ok());
        if let Ok(msg)=msg{
            prop_assert_eq!(msg.tlvs().map(|t|t.unwrap().value.len()+3).sum::<usize>(),payload.len());
        }
    }
}
