//! SLIMbus instance, power and deferred status messages.
use proptest::prelude::*;
use qmi::{
    Builder, Header, Message, ServiceError, Status,
    slimbus::{self as bus, Mode, Power, Request, Response},
};

fn roundtrip(request: Request, txn: u16) {
    let mut dst = [0u8; bus::REQUEST];
    let n = request.write(&mut dst, txn).unwrap();
    let msg = Message::parse(&dst[..n]).unwrap();
    assert_eq!(msg.header, Header::request(txn, request.id()));
    assert_eq!(Request::parse(msg), Ok(request));
    for status in [Status::OK, Status::failure(17)] {
        let mut response = [0u8; bus::REPLY];
        let n = bus::respond(&mut response, msg.header, status).unwrap();
        let reply = Message::parse(&response[..n]).unwrap();
        assert!(reply.header.matches(msg.header));
        assert_eq!(bus::status(reply), Ok(status));
        assert!(Request::parse(reply).is_err());
    }
}
#[test]
fn select_satellite() {
    let request = Request::Select {
        instance: 0x0102_0304,
        mode: Some(Mode::Satellite),
    };
    let mut bytes = [255; bus::REQUEST];
    assert_eq!(request.write(&mut bytes, 0x3132), Ok(bytes.len()));
    assert_eq!(
        bytes,
        [
            0, 0x32, 0x31, 0x20, 0, 14, 0, 1, 4, 0, 4, 3, 2, 1, 0x10, 4, 0, 1, 0, 0, 0
        ]
    );
    for n in 0..bytes.len() {
        assert!(request.write(&mut bytes[..n], 3).is_err());
    }
}
#[test]
fn deferred_power_and_status_are_independent() {
    let power = Request::Power {
        power: Power::Inactive,
        response: Some(Response::Deferred),
    };
    let mut bytes = [0; bus::REQUEST];
    power.write(&mut bytes, 2).unwrap();
    assert_eq!(
        bytes,
        [
            0, 2, 0, 0x21, 0, 14, 0, 1, 4, 0, 1, 0, 0, 0, 0x10, 4, 0, 2, 0, 0, 0
        ]
    );
    roundtrip(power, 2);
    roundtrip(Request::DeferredStatus, 3);
    roundtrip(Request::CheckFramer, 4);
    let n = Request::DeferredStatus.write(&mut bytes, 3).unwrap();
    assert_eq!(&bytes[..n], &[0, 3, 0, 0x23, 0, 0, 0]);
    let reply = Header::request(2, bus::POWER).response();
    assert!(!reply.matches(Message::parse(&bytes[..n]).unwrap().header));
}
#[test]
fn reject_unknown_enums_and_schemas() {
    let mut bytes = [0; bus::REQUEST];
    for (id, tag, value) in [
        (bus::POWER, 1, 0),
        (bus::POWER, 1, 3),
        (bus::POWER, 0x10, 0),
        (bus::SELECT, 0x10, u32::MAX),
    ] {
        let mut builder = Builder::new(&mut bytes, Header::request(1, id)).unwrap();
        builder.u32(1, if tag == 1 { value } else { 2 }).unwrap();
        if tag != 1 {
            builder.u32(tag, value).unwrap();
        }
        let n = builder.finish().unwrap();
        assert_eq!(
            Request::parse(Message::parse(&bytes[..n]).unwrap()),
            Err(ServiceError::Value(tag))
        );
    }
    for id in [
        bus::CHECK_FRAMER,
        bus::DEFERRED_STATUS,
        bus::POWER,
        bus::SELECT,
        0x24,
    ] {
        let mut builder = Builder::new(&mut bytes, Header::request(5, id)).unwrap();
        builder.u32(1, 1).unwrap();
        builder.u32(1, 2).unwrap();
        let n = builder.finish().unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert!(Request::parse(msg).is_err());
        assert!(bus::status(msg).is_err());
    }
}
proptest! {
    #[test]
    fn request_reply(txn:u16,instance:u32,choice in 0..3u8,on:bool){
        let mode=[None,Some(Mode::Satellite),Some(Mode::Master)][choice as usize];
        roundtrip(Request::Select{instance,mode},txn);
        let response=[None,Some(Response::Synchronous),Some(Response::Deferred)][choice as usize];
        let power=if on{Power::Active}else{Power::Inactive};
        roundtrip(Request::Power{power,response},txn);
    }
}
