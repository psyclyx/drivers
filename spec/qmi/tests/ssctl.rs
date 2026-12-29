//! SSCTL v2 envelope, counted fields and value validation.
use proptest::prelude::*;
use qmi::{
    Header, Message, ServiceError, Status,
    ssctl::{self, Driven, Event, Request, Response, Stage},
};
#[test]
fn counted_event_layout() {
    let mut bytes = [0; ssctl::MAX_REQUEST];
    let event = Event {
        name: b"adsp",
        stage: Stage::AfterPowerup,
        driven: Some(Driven::Forced),
    };
    let request = Request::Counted(event, 0x0102);
    let n = request.write(&mut bytes, 7).unwrap();
    assert_eq!(
        bytes[..n],
        [
            0, 7, 0, 0x25, 0, 29, 0, // header
            1, 5, 0, 4, b'a', b'd', b's', b'p', // name
            2, 4, 0, 1, 0, 0, 0, // stage
            3, 4, 0, 2, 1, 0, 0, // count
            0x10, 4, 0, 0, 0, 0, 0, // source
        ]
    );
    let message = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(Request::parse(message), Ok(request));
    let long = Event {
        name: b"123456789012345",
        ..event
    };
    let n = Request::Counted(long, 1).write(&mut bytes, 7);
    assert_eq!(n, Ok(ssctl::MAX_REQUEST));
    // The count is not optional.
    let n = Request::Event(event).write(&mut bytes, 7).unwrap();
    bytes[3] = 0x25;
    assert!(Request::parse(Message::parse(&bytes[..n]).unwrap()).is_err());
}
#[test]
fn packed_transition() {
    let req = Request::Event(Event {
        name: b"audio",
        stage: Stage::AfterShutdown,
        driven: Some(Driven::Forced),
    });
    let mut bytes = [0; ssctl::MAX_REQUEST];
    let n = req.write(&mut bytes, 0x1234).unwrap();
    assert_eq!(
        &bytes[..n],
        &[
            0, 0x34, 0x12, 0x23, 0, 23, 0, 1, 6, 0, 5, b'a', b'u', b'd', b'i', b'o', 2, 4, 0, 3, 0,
            0, 0, 0x10, 4, 0, 0, 0, 0, 0
        ]
    );
    assert_eq!(
        Request::parse(Message::parse(&bytes[..n]).unwrap()),
        Ok(req)
    );
    for (i, tag) in [(16, 2), (23, 0x10)] {
        let mut bad = bytes;
        bad[i + 3] = 10;
        assert_eq!(
            Request::parse(Message::parse(&bad[..n]).unwrap()),
            Err(ServiceError::Value(tag))
        );
    }
}
#[test]
fn independent_shutdown_reply_and_indication() {
    let mut bytes = [0; ssctl::MAX_RESPONSE];
    let n = Request::Shutdown.write(&mut bytes, 25).unwrap();
    assert_eq!(n, 7);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(Request::parse(msg), Ok(Request::Shutdown));
    let key = msg.header;
    let resp = Response {
        status: Status::OK,
        reason: None,
    };
    let n = resp.write(&mut bytes, key).unwrap();
    let reply = Message::parse(&bytes[..n]).unwrap();
    assert!(reply.header.matches(key));
    assert_eq!(Response::parse(reply), Ok(resp));
    assert!(ssctl::shutdown_ready(reply).is_err());
    let n = ssctl::ready(&mut bytes).unwrap();
    let ready = Message::parse(&bytes[..n]).unwrap();
    ssctl::shutdown_ready(ready).unwrap();
    assert!(Response::parse(ready).is_err());
}
#[test]
fn label_and_reason_limits() {
    let mut bytes = [0; ssctl::MAX_RESPONSE];
    for label in [b"".as_slice(), b"bad\0label", &[1; 16]] {
        let req = Request::Event(Event {
            name: label,
            stage: Stage::BeforePowerup,
            driven: None,
        });
        assert_eq!(req.write(&mut bytes, 1), Err(ServiceError::Value(1)));
    }
    let response = Response {
        status: Status::OK,
        reason: Some(&[0xff; 90]),
    };
    let request = Header::request(42, ssctl::GET_FAILURE_REASON);
    let n = response.write(&mut bytes, request).unwrap();
    assert_eq!(n, ssctl::MAX_RESPONSE);
    assert_eq!(
        Response::parse(Message::parse(&bytes).unwrap()),
        Ok(response)
    );
    assert_eq!(
        response.write(&mut bytes, Header::request(2, ssctl::SHUTDOWN)),
        Err(ServiceError::Value(0x10))
    );
    bytes[17] = 91;
    assert_eq!(
        Response::parse(Message::parse(&bytes).unwrap()),
        Err(ServiceError::Value(0x10))
    );
}
proptest! {
#[test]
fn round_trip_event(id:u16,name in proptest::collection::vec(1u8..=255,1..=15),phase in 0u32..4,mode in prop::option::of(0u32..2)){
let event=Event{name:&name,stage:Stage::parse(phase).unwrap(),driven:mode.map(|v|Driven::parse(v).unwrap())};
let req=Request::Event(event);
let mut bytes=[0;ssctl::MAX_REQUEST];
let n=req.write(&mut bytes,id).unwrap();
let m=Message::parse(&bytes[..n]).unwrap();
prop_assert_eq!(m.header.transaction,id);
prop_assert_eq!(Request::parse(m),Ok(req));
}
#[test]
fn reason_preserves_binary_data(id:u16,error:u16,raw in prop::option::of(proptest::collection::vec(any::<u8>(),0..=90))){
let resp=Response{status:Status::failure(error),reason:raw.as_deref()};
let mut bytes=[0;ssctl::MAX_RESPONSE];
let n=resp.write(&mut bytes,Header::request(id,ssctl::GET_FAILURE_REASON)).unwrap();
prop_assert_eq!(Response::parse(Message::parse(&bytes[..n]).unwrap()),Ok(resp));
}
}
