//! Header vectors and property tests.
use aoc_command::{Container, Error, Header, Kind, MAX_PAYLOAD, Packet};
use proptest::prelude::*;
#[test]
fn output_source() {
    let h = Header::command(255, 201, 2).unwrap();
    let mut wire = [0xcc; 11];
    assert_eq!(h.encode(&mut wire, &[1, 1]), Ok(10));
    assert_eq!(wire, [0, 255, 10, 0, 201, 0, 0, 0, 1, 1, 0xcc]);
    assert_eq!(Packet::parse(&wire), Err(Error::Length));
    assert_eq!(Packet::parse(&wire[..10]).unwrap().payload, [1, 1]);
    wire[6..8].copy_from_slice(&(-42i16).to_le_bytes());
    let response = Header::parse(&wire).unwrap();
    assert!(response.matches(h));
    assert_eq!(response.reply, -42);
    wire[0] = 4;
    assert!(!Header::parse(&wire).unwrap().matches(h));
    wire[0] = 1;
    assert_eq!(
        Container::parse(&wire[..4]).unwrap().kind,
        Kind::Notification
    );
    assert_eq!(Header::parse(&wire), Err(Error::Kind(1)));
}
#[test]
fn invalid_lengths_are_atomic() {
    assert_eq!(Header::command(0, 0, usize::MAX), Err(Error::Length));
    let h = Header::command(0, 1, MAX_PAYLOAD).unwrap();
    assert_eq!(h.len, u16::MAX);
    let mut dst = [0xaa; 8];
    assert_eq!(h.write(&mut dst), Err(Error::Short));
    assert_eq!(h.encode(&mut dst, &[]), Err(Error::Length));
    assert_eq!(dst, [0xaa; 8]);
}
proptest! {
    #[test]
    fn round_trip(id in any::<u16>(),counter in any::<u8>(),reply in any::<i16>(),ack in any::<bool>(),data in prop::collection::vec(any::<u8>(),0..256)){
        let mut h=Header::command(counter,id,data.len()).unwrap();
        h.reply=reply;
        if !ack{h.kind=Kind::NoAck;}
        let mut dst=vec![0;data.len()+8];
        h.encode(&mut dst,&data).unwrap();
        let p=Packet::parse(&dst).unwrap();
        prop_assert_eq!(p.header,h);
        prop_assert_eq!(p.payload,data.as_slice());
        prop_assert_eq!(p.header.matches(h),ack);
    }
    #[test]
    fn truncation(data in prop::collection::vec(any::<u8>(),0..80)){
        if let Ok(p)=Packet::parse(&data){
            prop_assert_eq!(p.payload.len()+8,data.len());
            prop_assert_eq!(p.header.len as usize,data.len());
        }
    }
}
