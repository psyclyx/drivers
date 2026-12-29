//! Independent TS and TMD v1 vectors and rejection boundaries.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Message, ServiceError, Status,
    thermal::{
        self, Device, Service,
        cooling::{self, Action},
        sensor::{self, Cause},
    },
};
const LIST: Header = Header::request(10, thermal::LIST);
#[test]
fn count_in_nested_strings() {
    let mut bytes = [0; 80];
    let req = sensor::Registration {
        name: b"pa",
        current: false,
        high: Some(0x4228_0000),
        low: Some(0xc020_0000),
        sequence: None,
    };
    let n = req.write(&mut bytes, 0x1234).unwrap();
    assert_eq!(
        &bytes[..n],
        &[
            0, 0x34, 0x12, 0x21, 0, 24, 0, 1, 3, 0, 2, b'p', b'a', 2, 1, 0, 0, 0x10, 4, 0, 0, 0,
            0x28, 0x42, 0x11, 4, 0, 0, 0, 0x20, 0xc0
        ]
    );
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::Registration::parse(msg).unwrap(), req);
    let header = msg.header;
    let n = sensor::reply(&mut bytes, header, Status::failure(3)).unwrap();
    assert_eq!(
        sensor::status(Message::parse(&bytes[..n]).unwrap()).unwrap(),
        Status::failure(3)
    );
}
#[test]
fn exact_capacity() {
    let mut bytes = [0; sensor::MAX_RECEIVE];
    let input = [Device {
        name: &[b'p'; 32],
        maximum: None,
    }; 97];
    assert!(
        Service::Sensor
            .write(&mut bytes, LIST, Status::OK, Some(&input))
            .is_err()
    );
    let n = Service::Sensor
        .write(&mut bytes, LIST, Status::OK, Some(&input[..96]))
        .unwrap();
    assert_eq!(n, bytes.len());
    assert!(
        Service::Sensor
            .parse(Message::parse(&bytes).unwrap())
            .unwrap()
            .devices()
            .eq(input[..96].iter().copied())
    );
    let mut out = [0; cooling::MAX_RECEIVE];
    let input = [Device {
        name: &[b't'; 32],
        maximum: Some(255),
    }; 32];
    assert_eq!(
        Service::Cooling
            .write(&mut out, LIST, Status::OK, Some(&input))
            .unwrap(),
        out.len()
    );
    assert!(
        Service::Cooling
            .parse(Message::parse(&out).unwrap())
            .unwrap()
            .devices()
            .eq(input)
    );
    assert!(
        Service::Sensor
            .write(&mut bytes, LIST, Status::OK, Some(&input))
            .is_err()
    );
}
#[test]
fn cooling_extension() {
    let mut out = [0; cooling::MAX_EXTENDED];
    let input = [Device {
        name: &[b't'; 32],
        maximum: Some(7),
    }; 97];
    let write =
        |out: &mut [u8], n: usize| Service::Cooling.write(out, LIST, Status::OK, Some(&input[..n]));
    assert!(write(&mut out, 97).is_err());
    assert_eq!(write(&mut out, 96), Ok(out.len()));
    let list = Service::Cooling
        .parse(Message::parse(&out).unwrap())
        .unwrap();
    assert!(list.devices().eq(input[..96].iter().copied()));
}
#[test]
fn sensors_of_version_two() {
    let service = Service::SensorV2;
    assert_eq!((service.id(), service.version()), (0x17, 2));
    let mut bytes = [0; sensor::v2::MAX_RECEIVE];
    let n = sensor::v2::count(&mut bytes, 1).unwrap();
    assert_eq!(bytes[..n], [0, 1, 0, 0x30, 0, 0, 0]);
    let request = Message::parse(&bytes[..n]).unwrap().header;
    let n = sensor::v2::counted(&mut bytes, request, Status::OK, 97).unwrap();
    assert_eq!(
        bytes[..n],
        [
            2, 1, 0, 0x30, 0, 14, 0, 2, 4, 0, 0, 0, 0, 0, 3, 4, 0, 97, 0, 0, 0
        ]
    );
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::v2::total(msg), Ok((Status::OK, 97)));
    let n = sensor::v2::list(&mut bytes, 2, 1).unwrap();
    assert_eq!(bytes[..n], [0, 2, 0, 0x31, 0, 7, 0, 1, 4, 0, 1, 0, 0, 0]);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::v2::page(msg), Ok(1));
    let request = msg.header;
    // A whole page is in one array.
    let input = [Device {
        name: &[b'p'; 32],
        maximum: None,
    }; 96];
    let n = service.write(&mut bytes, request, Status::OK, Some(&input));
    assert_eq!(n, Ok(bytes.len()));
    assert_eq!(bytes[14..18], [0x10, 0x61, 0x0c, 96]);
    let msg = Message::parse(&bytes).unwrap();
    assert!(service.parse(msg).unwrap().devices().eq(input));
    assert!(Service::Sensor.parse(msg).is_err());
    // The same fields under other numbers.
    let req = sensor::Registration {
        name: b"pa",
        current: false,
        high: Some(40000),
        low: Some((-2500i32).cast_unsigned()),
        sequence: None,
    };
    let n = req.write_v2(&mut bytes, 3).unwrap();
    assert_eq!(bytes[3], 0x32);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::Registration::parse(msg), Ok(req));
    let request = msg.header;
    let n = sensor::reply(&mut bytes, request, Status::OK).unwrap();
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::status(msg), Ok(Status::OK));
    let report = sensor::Report {
        name: b"pa",
        cause: Cause::High,
        temperature: Some(40000),
        sequence: None,
    };
    let n = report.write_v2(&mut bytes, 4).unwrap();
    assert_eq!(bytes[3], 0x33);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(sensor::Report::parse(msg), Ok(report));
}
#[test]
fn optional_base_and_extension() {
    let mut bytes = [0; 64];
    for (entries, present) in [(None, false), (Some(&[][..]), true)] {
        let n = Service::Sensor
            .write(&mut bytes, LIST, Status::OK, entries)
            .unwrap();
        let inventory = Service::Sensor
            .parse(Message::parse(&bytes[..n]).unwrap())
            .unwrap();
        assert_eq!(inventory.present, present);
        assert_eq!(inventory.devices().next(), None);
    }
    let mut w = Builder::new(&mut bytes, LIST.response()).unwrap();
    w.status(Status::OK).unwrap();
    w.bytes(0x11, &[1, 1, b'b']).unwrap();
    let n = w.finish().unwrap();
    let list = Service::Sensor
        .parse(Message::parse(&bytes[..n]).unwrap())
        .unwrap();
    assert_eq!(list.devices().next().unwrap().name, b"b");
}
#[test]
fn reject_malformed_lists() {
    for data in [
        &[][..],
        &[0, 0],
        &[1],
        &[1, 0],
        &[1, 1, 0],
        &[1, 2, b'c'],
        &[33],
        &[2, 1, b'x'],
    ] {
        let mut bytes = [0; 64];
        let mut w = Builder::new(&mut bytes, LIST.response()).unwrap();
        w.status(Status::OK).unwrap();
        w.bytes(0x10, data).unwrap();
        let n = w.finish().unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        for service in [Service::Sensor, Service::Cooling] {
            assert!(service.parse(msg).is_err());
        }
    }
}
#[test]
fn cooling_commands() {
    let mut bytes = [0; cooling::MAX_REQUEST];
    for action in [
        Action::Get,
        Action::Set(125),
        Action::Subscribe(true),
        Action::Subscribe(false),
    ] {
        let req = cooling::Request {
            name: &[b'a'; 32],
            action,
        };
        let n = req.write(&mut bytes, 3).unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(cooling::Request::parse(msg).unwrap(), req);
        let query = action == Action::Get;
        let reply = cooling::Response {
            status: Status::OK,
            current: query.then_some(8),
            requested: query.then_some(5),
        };
        let header = msg.header;
        let n = reply.write(&mut bytes, header).unwrap();
        assert_eq!(
            cooling::Response::parse(Message::parse(&bytes[..n]).unwrap()).unwrap(),
            reply
        );
    }
    let report = cooling::Report {
        name: b"c",
        current: 9,
    };
    let n = report.write(&mut bytes, 3).unwrap();
    assert_eq!(
        &bytes[..n],
        &[4, 3, 0, 0x25, 0, 9, 0, 1, 2, 0, 1, b'c', 2, 1, 0, 9]
    );
    assert_eq!(
        cooling::Report::parse(Message::parse(&bytes[..n]).unwrap()).unwrap(),
        report
    );
}
#[test]
fn scalar_widths_and_duplicates() {
    let msg = Message {
        header: LIST,
        payload: &[16, 1, 0, 2, 17, 0, 0, 18, 1, 0, 7, 18, 1, 0, 9],
    };
    assert_eq!(msg.optional_u8(16), Ok(Some(2)));
    assert_eq!(msg.optional_u32(16), Err(Error::Width(16)));
    assert_eq!(msg.optional_u16(17), Err(Error::Width(17)));
    assert_eq!(msg.optional_u8(18), Err(Error::Duplicate(18)));
    assert_eq!(msg.optional_i64(19), Ok(None));
    let m = Message {
        header: Header::indication(sensor::REPORT),
        payload: &[1, 2, 0, 1, b'f', 2, 4, 0, 3, 0, 0, 0],
    };
    assert_eq!(sensor::Report::parse(m), Err(ServiceError::Value(2)));
}
proptest! {
    #[test]
    fn sample_bits(temperature in proptest::option::of(any::<u32>()),sequence in proptest::option::of(any::<u32>()),code in 0..3u32){
        let report=sensor::Report{name:b"t0",cause:Cause::parse(code).unwrap(),temperature,sequence};
        let mut bytes=[0;64];
        let n=report.write(&mut bytes,15).unwrap();
        prop_assert_eq!(sensor::Report::parse(Message::parse(&bytes[..n]).unwrap()).unwrap(),report);
    }
    #[test]
    fn configuration_roundtrip(name in proptest::collection::vec(1..=255u8,1..=32),current:bool,high:u32,low:u32,sequence:u32){
        let req=sensor::Registration{name:&name,current,high:Some(high),low:Some(low),sequence:Some(sequence)};
        let mut bytes=[0;sensor::MAX_REQUEST];
        let n=req.write(&mut bytes,1).unwrap();
        prop_assert_eq!(sensor::Registration::parse(Message::parse(&bytes[..n]).unwrap()).unwrap(),req);
    }
}
