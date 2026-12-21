//! Channel framing vectors, byte order and payload limits.
use aoc_channel::{
    Control, Endpoint, Flow, Id, Lane, MAX_PACKET, MAX_PAYLOAD, Service, wire::Message,
};
use proptest::prelude::*;
#[test]
fn control_and_data_vectors() {
    let id = Id::new(0x1234_5678).unwrap();
    for (op, c) in [
        Control::Open(id),
        Control::Close(id),
        Control::Block(id),
        Control::Unblock(id),
        Control::Suspend,
        Control::Resume,
    ]
    .into_iter()
    .enumerate()
    {
        let encoded = c.encode();
        assert_eq!(encoded[..8], [0, 0, 0, 0, op as u8, 0, 0, 0]);
        assert_eq!(
            encoded[8..],
            if op < 4 {
                [0x78, 0x56, 0x34, 0x12]
            } else {
                [0; 4]
            }
        );
        assert_eq!(Control::parse(&encoded), Ok(c));
        assert!(Message::parse(&encoded).is_err());
        assert!(Control::parse(&encoded[..11]).is_err());
    }
    let m = Message {
        id,
        non_wake: true,
        payload: b"abc",
    };
    let mut out = [0xff; 8];
    assert_eq!(m.encode(&mut out), Ok(7));
    assert_eq!(out, [0x78, 0x56, 0x34, 0x92, 97, 98, 99, 255]);
    assert_eq!(Message::parse(&out[..7]), Ok(m));
    assert!(m.encode(&mut out[..6]).is_err());
    assert!(Id::new(0).is_none());
    assert!(Id::new(0x8000_0001).is_none());
    assert!(Message::parse(&[0; 3]).is_err());
    assert!(Message::parse(&[0; MAX_PACKET + 1]).is_err());
}
#[test]
fn endpoint_names_and_flow_bounds() {
    let mut seen = 0;
    for (service, name) in [
        (Service::Usf, "usf"),
        (Service::Chre, "chre"),
        (Service::Bluetooth, "bt"),
    ] {
        let ep = Endpoint {
            service,
            lane: Lane::Wake,
        };
        assert_eq!(ep.name(), format!("com.google.{name}"));
        assert_eq!(
            ep.sibling().name(),
            format!("com.google.{name}.non_wake_up")
        );
        assert_eq!(ep.sibling().sibling(), ep);
        seen |= 1 << ep.index() | 1 << ep.sibling().index();
    }
    assert_eq!(seen, 63);
    assert!(Flow::linux(0).is_none());
    assert!(Flow::linux(u32::MAX).is_none());
    let flow = Flow::linux(4).unwrap();
    assert_eq!(
        flow,
        Flow {
            pause: 5,
            resume: 3
        }
    );
    assert!(!flow.valid(4));
    assert!(flow.valid(5));
}
proptest! {
    #[test]
    fn arbitrary_payload_roundtrip(raw in 1_u32..0x8000_0000,non_wake in any::<bool>(),data in prop::collection::vec(any::<u8>(),0..MAX_PAYLOAD+4)){
        let id=Id::new(raw).unwrap();
        let m=Message{id,non_wake,payload:&data};
        let mut out=[0;MAX_PACKET];
        let result=m.encode(&mut out);
        prop_assert_eq!(result.is_ok(),data.len()<=MAX_PAYLOAD);
        if let Ok(n)=result{
            prop_assert_eq!(n,data.len()+4);
            prop_assert_eq!(Message::parse(&out[..n]),Ok(m));
        }
    }
}
