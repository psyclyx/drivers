//! Fixed vectors and arbitrary packed event framing.
use google_tbn::{Event, Gesture, Owner, Request, Response, wire::MAX_EVENT};
use proptest::prelude::*;
#[test]
fn packed_request_and_negative_status() {
    let request = Request {
        id: 0x1234_5678,
        owner: Owner::Host,
    };
    assert_eq!(request.encode(), [0x78, 0x56, 0x34, 0x12, 2, 0, 0, 0]);
    assert_eq!(Request::parse(&request.encode()), Ok(request));
    assert_eq!(
        Event::parse(&[0x78, 0x56, 0x34, 0x12, 0xf0, 255, 255, 255, 2, 0, 0, 0, 0]),
        Ok(Event::Response(Response {
            request,
            status: -16,
            woke: false
        }))
    );
    assert!(Request::parse(&[0; 8]).is_err());
    assert!(Request::parse(&[0; 7]).is_err());
    let mut response = [0; 13];
    response[8] = 1;
    response[12] = 2;
    assert!(Event::parse(&response).is_err());
    response[12] = 1;
    assert!(Event::parse(&response[..12]).is_err());
    assert_eq!(
        Event::parse(&response),
        Ok(Event::Response(Response {
            request: Request {
                id: 0,
                owner: Owner::Hub
            },
            status: 0,
            woke: true
        }))
    );
}
#[test]
fn reset_tolerates_extra_header_data() {
    let mut buf = [0; 65];
    buf[8] = 3;
    for n in 0..=65 {
        assert_eq!(Event::parse(&buf[..n]).is_ok(), (12..=64).contains(&n));
    }
    buf[8] = 4;
    buf[20] = 0xe0;
    buf[21] = 0xff;
    let Event::Gesture(gesture) = Event::parse(&buf[..22]).unwrap() else {
        panic!()
    };
    assert_eq!(gesture.angle, -32);
    assert!(Event::parse(&buf[..23]).is_err());
}
proptest! {
    #[test]
    fn packed_gesture(id in any::<u32>(),status in any::<i32>(),values in any::<[u16;4]>(),angle in any::<i16>()){
        let g=Gesture{id,status,x:values[0],y:values[1],major:values[2],minor:values[3],angle};
        let mut bytes=[0xa5;MAX_EVENT];
        let n=Event::Gesture(g).encode(&mut bytes);
        prop_assert_eq!(n,22);
        prop_assert_eq!(Event::parse(&bytes[..n]),Ok(Event::Gesture(g)));
        prop_assert!(bytes[n..].iter().all(|&v|v==0xa5));
    }
    #[test]
    fn arbitrary_messages(bytes in prop::collection::vec(any::<u8>(),0..90)){
        if let Ok(event)=Event::parse(&bytes){
            let mut packed=[0;MAX_EVENT];
            let n=event.encode(&mut packed);
            prop_assert_eq!(&bytes[..n],&packed[..n]);
        }
        if let Ok(request)=Request::parse(&bytes){
            prop_assert_eq!(request.encode().to_vec(),bytes);
        }
    }
}
