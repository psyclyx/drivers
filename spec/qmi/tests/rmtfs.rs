//! RMTFS v01 envelopes, lengths and record fields.
use qmi::{
    Header, Message, Status,
    rmtfs::{self, Direction, Entry, Request, Response, Vector},
};

const E: Entry = Entry {
    sector: 0x0403_0201,
    address: 0x0807_0605,
    count: 0x0c0b_0a09,
};

fn transfer(entries: &[Entry], force: bool) -> Request<'_> {
    Request::Transfer {
        caller: 7,
        direction: Direction::Write,
        entries: Vector::new(entries),
        force,
    }
}

#[test]
fn vector_layout() {
    let raw = [
        0, 0x23, 1, 3, 0, 31, 0, 1, 4, 0, 7, 0, 0, 0, 2, 1, 0, 1, 3, 13, 0, 1, 1, 2, 3, 4, 5, 6, 7,
        8, 9, 10, 11, 12, 4, 1, 0, 1,
    ];
    let mut out = [0; 38];
    assert_eq!(transfer(&[E], true).encode(&mut out, 0x123), Ok(raw.len()));
    assert_eq!(out, raw);
    let req = Request::parse(Message::parse(&out).unwrap()).unwrap();
    let Request::Transfer {
        caller,
        direction,
        entries,
        force,
    } = req
    else {
        panic!()
    };
    assert_eq!(direction, Direction::Write);
    assert_eq!(caller, 7);
    assert!(force);
    assert_eq!(entries.get(0), Some(E));
    assert!(entries.get(1).is_none());
    for i in [17, 21, 37] {
        let mut bad = out;
        bad[i] = 2;
        assert!(Request::parse(Message::parse(&bad).unwrap()).is_err());
    }
}

#[test]
fn exact_identifiers() {
    let mut b = [0; 300];
    let name = [b'a'; 256];
    let n = Request::Open(&name[..255]).encode(&mut b, 1).unwrap();
    assert_eq!(n, 265);
    assert!(
        matches!(Request::parse(Message::parse(&b[..n]).unwrap()),Ok(Request::Open(v)) if v==&name[..255])
    );
    for bad in [&name[..], &[], b"ab\0cd", b"ab\0"] {
        assert!(Request::Open(bad).encode(&mut b, 1).is_err());
    }
    b[n - 1] = 0;
    assert!(Request::parse(Message::parse(&b[..n]).unwrap()).is_err());
}

#[test]
fn maximum_wire_sizes() {
    let mut b = [0; rmtfs::MAX_REQUEST];
    let n = transfer(&[E; 255], false).encode(&mut b, 0).unwrap();
    assert_eq!(n, b.len());
    assert!(transfer(&[E; 256], false).encode(&mut b, 0).is_err());
    assert!(
        transfer(&[E; 255], false)
            .encode(&mut b[..n - 1], 0)
            .is_err()
    );
    let mut buf = [0; rmtfs::MAX_RESPONSE];
    let r = Response::Buffer(u64::MAX);
    assert_eq!(
        r.encode(&mut buf, Header::request(1, rmtfs::ALLOCATE)),
        Ok(buf.len())
    );
    assert_eq!(Response::parse(Message::parse(&buf).unwrap()), Ok(r));
}

#[test]
fn reply_schemas() {
    for (req, response) in [
        (Request::Open(b"object"), Response::Opened(2)),
        (
            Request::Allocate {
                caller: 2,
                bytes: 4096,
            },
            Response::Buffer(0x1234_0000),
        ),
        (transfer(&[], true), Response::Done),
        (Request::DeviceError(2), Response::Device(3)),
        (Request::Close(2), Response::Done),
    ] {
        let mut b = [0; 60];
        let n = req.encode(&mut b, 9).unwrap();
        let msg = Message::parse(&b[..n]).unwrap();
        let header = msg.header;
        assert_eq!(Request::parse(msg).unwrap().id(), req.id());
        assert!(Response::parse(msg).is_err());
        for r in [
            response,
            Response::Refused(rmtfs::INTERNAL),
            Response::Refused(rmtfs::MALFORMED),
        ] {
            let n = r.encode(&mut b, header).unwrap();
            let reply = Message::parse(&b[..n]).unwrap();
            assert!(reply.header.matches(header));
            assert!(Request::parse(reply).is_err());
            assert_eq!(Response::parse(reply), Ok(r));
        }
        assert!(
            Response::Refused(Status::OK)
                .encode(&mut b, header)
                .is_err()
        );
        assert!(response.encode(&mut b, header.response()).is_err());
    }
}

#[test]
fn force_sync_is_counted_in_callers() {
    let ids = core::array::from_fn::<_, 10, _>(|i| i as u32 * 0x1111_1111);
    let mut b = [0; rmtfs::MAX_INDICATION];
    assert_eq!(rmtfs::force_sync(&mut b, 3, &ids), Ok(b.len()));
    let list = rmtfs::sync_callers(Message::parse(&b).unwrap()).unwrap();
    assert_eq!(list.iter().collect::<Vec<_>>(), ids);
    assert!(rmtfs::force_sync(&mut b, 3, &[0; 11]).is_err());
}

use proptest::prelude::*;
proptest! {
    #[test]
    fn extent_vectors(entries in prop::collection::vec((any::<u32>(),any::<u32>(),any::<u32>()),0..35),force in any::<bool>()){
        let records=entries.into_iter().map(|(sector,address,count)|Entry{sector,address,count}).collect::<Vec<_>>();
        let mut bytes=[0;rmtfs::MAX_REQUEST];
        let len=transfer(&records,force).encode(&mut bytes,3).unwrap();
        let q=Request::parse(Message::parse(&bytes[..len]).unwrap()).unwrap();
        if let Request::Transfer{entries,force:f,..}=q{
            prop_assert_eq!(force,f);
            prop_assert_eq!(records,entries.iter().collect::<Vec<_>>());
        }else{prop_assert!(false);}
    }
}
