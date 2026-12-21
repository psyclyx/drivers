//! Data-port management, WDA format negotiation and DFC service vectors.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Kind, Message, ServiceError, ServiceResult, Status,
    data::Endpoint,
    dfc::{self, Ancillary, Bearer, Family, Grant, Indication, Link, Qos, Registration},
    dpm::{self, Control, Hardware, Ports, Software},
    packed::{Array, Sequence},
    wda::{self, Aggregation, Current, Format, Loopback},
};
const EP: Endpoint = Endpoint {
    kind: Endpoint::EMBEDDED,
    interface: 11,
};
const BEARER: Bearer = Bearer {
    subscription: 2,
    mux: 9,
    id: 4,
};
const UP: Aggregation = Aggregation {
    protocol: Some(wda::V4),
    packets: Some(32),
    bytes: Some(16384),
};
const DOWN: Aggregation = Aggregation {
    protocol: Some(wda::V5),
    packets: Some(16),
    bytes: Some(32768),
};
const FORMAT: Format = Format::raw(UP, DOWN);
fn parse(b: &[u8]) -> Message<'_> {
    Message::parse(b).unwrap()
}
#[test]
fn dpm_names_wrap_different_sides() {
    let names = [
        Control {
            name: b"CTL",
            endpoint: EP,
        },
        Control {
            name: b"other",
            endpoint: Endpoint {
                kind: 2,
                interface: 21,
            },
        },
    ];
    let sw = [Software {
        endpoint: EP,
        name: b"DATA",
    }];
    let hw = [Hardware {
        endpoint: EP,
        rx: 61,
        tx: 12,
    }];
    let p = Ports {
        control: Some(Sequence::new(&names)),
        hardware: Some(Array::new(&hw)),
        software: Some(Sequence::new(&sw)),
    };
    let req = dpm::Request::Open(p);
    let mut b = [0; 128];
    let n = req.write(&mut b, 4).unwrap();
    let msg = parse(&b[..n]);
    assert_eq!(msg.header, Header::request(4, dpm::OPEN));
    assert_eq!(
        &msg.bytes(0x10).unwrap()[..13],
        &[2, 3, b'C', b'T', b'L', 4, 0, 0, 0, 11, 0, 0, 0]
    );
    assert_eq!(
        msg.bytes(0x11).unwrap(),
        [1, 4, 0, 0, 0, 11, 0, 0, 0, 61, 0, 0, 0, 12, 0, 0, 0]
    );
    assert_eq!(
        msg.bytes(0x12).unwrap(),
        [1, 4, 0, 0, 0, 11, 0, 0, 0, 4, b'D', b'A', b'T', b'A']
    );
    let dpm::Request::Open(read) = dpm::Request::parse(msg).unwrap() else {
        panic!()
    };
    assert!(read.control.unwrap().iter().eq(names));
    assert!(read.hardware.unwrap().iter().eq(hw));
    assert!(read.software.unwrap().iter().eq(sw));
    let mut out = [0; 128];
    let m = dpm::Request::Open(read).write(&mut out, 4).unwrap();
    assert_eq!(out[..m], b[..n]);
    let m = qmi::respond(&mut out, msg.header, Status::OK).unwrap();
    assert_eq!(qmi::status(parse(&out[..m]), req.id()), Ok(Status::OK));
    b[11] = 255;
    assert!(matches!(
        dpm::Request::parse(parse(&b[..n])),
        Err(ServiceError::Wire(Error::Width(0x10)))
    ));
    let n = dpm::Request::Close.write(&mut b, 5).unwrap();
    assert_eq!(n, 7);
    assert!(matches!(
        dpm::Request::parse(parse(&b[..n])),
        Ok(dpm::Request::Close)
    ));
}
#[test]
fn dpm_bounds_before_reserving() {
    let name = [0; 256];
    let control = [Control {
        name: &name,
        endpoint: EP,
    }];
    let req = dpm::Request::Open(Ports {
        control: Some(Sequence::new(&control)),
        ..Ports::default()
    });
    let mut b = [0x44; 512];
    assert_eq!(req.write(&mut b, 0), Err(ServiceError::Value(0x10)));
    assert_eq!(b, [0x44; 512]);
    assert!(Sequence::<Control<'_>>::parse(&[1, 1, 2, 3, 4, 5], 2, 255).is_err());
    assert!(Sequence::<Control<'_>>::parse(&[0, 4], 2, 255).is_err());
}
#[test]
fn wda_set_get_and_reply_tags() {
    let mut b = [0; 128];
    let mut out = [0; 128];
    for req in [
        wda::Request::Set(FORMAT, Some(EP)),
        wda::Request::Get(Some(EP)),
    ] {
        let n = req.write(&mut b, 9).unwrap();
        let msg = parse(&b[..n]);
        assert_eq!(wda::Request::parse(msg), Ok(req));
        if req.id() == wda::SET {
            assert_eq!(msg.array(0x17), Ok([4, 0, 0, 0, 11, 0, 0, 0]));
            assert_eq!(msg.u32(0x1b), Ok(32));
            assert_eq!(msg.u32(0x1c), Ok(16384));
            assert_eq!(msg.u32(0x13), Ok(9));
            assert_eq!(msg.u32(0x11), Ok(2));
        } else {
            assert_eq!(msg.array(0x10), Ok(EP.bytes()));
        }
        let reply = wda::Reply::Format(Current {
            format: FORMAT,
            padding: Some(4),
            flow: Some(true),
        });
        let m = reply.write(&mut out, msg.header, Status::OK).unwrap();
        let response = parse(&out[..m]);
        assert!(response.header.matches(msg.header));
        assert_eq!(response.u32(0x17), Ok(32));
        assert_eq!(response.u32(0x18), Ok(16384));
        assert_eq!(response.u8(0x1b), Ok(1));
        assert_eq!(response.u32(0x1a), Ok(4));
        assert_eq!(wda::Reply::parse(response), Ok((Status::OK, reply)));
        assert!(
            wda::Reply::Done
                .write(&mut out, msg.header, Status::OK)
                .is_err()
        );
    }
}
#[test]
fn wda_power_and_loopback() {
    use wda::{Reply as A, Request as R};
    let mut b = [0; 64];
    let l = Loopback {
        enabled: true,
        replication: Some(7),
    };
    for (req, resp) in [
        (
            R::Power(EP, Some(wda::ALL)),
            A::Power(Some(wda::MARKERS | wda::FLOW)),
        ),
        (R::Enable(true), A::Done),
        (R::Enable(false), A::Done),
        (R::Loopback(l), A::Done),
        (R::Capability(EP, Some(1)), A::Capability(Some(1))),
        (R::Ethernet, A::Ethernet(Some(2))),
    ] {
        let n = req.write(&mut b, 3).unwrap();
        let msg = parse(&b[..n]);
        assert_eq!(R::parse(msg), Ok(req));
        let header = msg.header;
        let m = resp.write(&mut b, header, Status::OK).unwrap();
        assert_eq!(A::parse(parse(&b[..m])), Ok((Status::OK, resp)));
    }
    let n = l.indicate(&mut b, 6).unwrap();
    let msg = parse(&b[..n]);
    assert_eq!(msg.header.kind, Kind::Indication);
    assert_eq!(Loopback::indication(msg), Ok(l));
    assert!(R::parse(msg).is_err());
    let n = R::Enable(true).write(&mut b, 4).unwrap();
    b[n - 1] = 2;
    assert_eq!(R::parse(parse(&b[..n])), Err(ServiceError::Value(1)));
}
#[test]
fn dfc_bind_register_and_queries() {
    let mut b = [0; 48];
    let n = dfc::Request::Bind(Some(EP)).write(&mut b, 0x102).unwrap();
    assert_eq!(
        b[..n],
        [0, 2, 1, 0x20, 0, 11, 0, 16, 8, 0, 4, 0, 0, 0, 11, 0, 0, 0]
    );
    assert!(matches!(
        dfc::Request::parse(parse(&b[..n])),
        Ok(dfc::Request::Bind(Some(EP)))
    ));
    let cfg = Registration {
        flow: Some(true),
        link: Some(false),
    };
    let n = dfc::Request::Register(cfg).write(&mut b, 8).unwrap();
    assert!(matches!(dfc::Request::parse(parse(&b[..n])),Ok(dfc::Request::Register(c)) if c==cfg));
    for list in [
        None,
        Some(&[][..]),
        Some(&[3, 4, 7][..]),
        Some(&[0; 16][..]),
    ] {
        let n = dfc::Request::Query(list).write(&mut b, 5).unwrap();
        assert!(
            matches!(dfc::Request::parse(parse(&b[..n])),Ok(dfc::Request::Query(got))if got==list)
        );
    }
    assert_eq!(
        dfc::Request::Query(Some(&[0; 17])).write(&mut b, 5),
        Err(ServiceError::Value(0x10))
    );
}
fn make(qos: &[Qos]) -> Grant<'_> {
    Grant {
        bearer: BEARER,
        bytes: 0x1234_5678,
        sequence: 0x3456,
        qos: Sequence::new(qos),
    }
}
#[test]
fn dfc_wire_nested_lists() {
    let flows = [Qos { id: 77, family: 4 }, Qos { id: 99, family: 6 }];
    let grants = [
        make(&flows),
        Grant {
            bearer: Bearer { id: 7, ..BEARER },
            ..make(&[])
        },
    ];
    let flags = [Ancillary {
        bearer: BEARER,
        flags: dfc::BIDIRECTIONAL,
    }];
    let indication = dfc::Flow {
        grants: Some(Sequence::new(&grants)),
        ack: Some(true),
        ancillary: Some(Array::new(&flags)),
    };
    let mut b = [0; 128];
    let n = Indication::Flow(indication).write(&mut b, 10).unwrap();
    let msg = parse(&b[..n]);
    assert_eq!(
        msg.header,
        Header {
            kind: Kind::Indication,
            transaction: 10,
            id: 0x22
        }
    );
    assert_eq!(
        msg.bytes(0x10).unwrap(),
        [
            2, 2, 9, 4, 0x78, 0x56, 0x34, 0x12, 0x56, 0x34, 2, 77, 0, 0, 0, 4, 0, 0, 0, 99, 0, 0,
            0, 6, 0, 0, 0, 2, 9, 7, 0x78, 0x56, 0x34, 0x12, 0x56, 0x34, 0
        ]
    );
    assert_eq!(msg.bytes(0x12).unwrap(), [1, 2, 9, 4, 1, 0, 0, 0]);
    let Indication::Flow(got) = Indication::parse(msg).unwrap() else {
        panic!()
    };
    assert_eq!(got.flags(BEARER), 1);
    assert_eq!(got.flags(grants[1].bearer), 0);
    assert_eq!(got.ack, Some(true));
    let mut iter = got.grants.unwrap().iter();
    assert!(iter.next().unwrap().qos.iter().eq(flows));
    assert!(iter.next().unwrap().qos.is_empty());
    assert!(iter.next().is_none());
    let mut out = [0; 128];
    let header = Header::request(17, dfc::QUERY);
    let size = dfc::reply(&mut out, header, Status::OK, got.grants).unwrap();
    let response = parse(&out[..size]);
    assert!(response.header.matches(header));
    let (status, list) = dfc::grants(response).unwrap();
    assert_eq!(status, Status::OK);
    assert_eq!(list.unwrap().len(), 2);
    assert_eq!(response.get(0x10), msg.get(0x10));
}
#[test]
fn dfc_status_and_nested_rejection() {
    let entries = [Family {
        bearer: BEARER,
        family: 6,
    }];
    let mut b = [0; 128];
    let n = Indication::Link(Link {
        up: false,
        bearers: Some(Array::new(&entries)),
    })
    .write(&mut b, 7)
    .unwrap();
    let Indication::Link(l) = Indication::parse(parse(&b[..n])).unwrap() else {
        panic!()
    };
    assert!(!l.up);
    assert_eq!(l.bearers.unwrap().get(0), Some(entries[0]));
    let qos = [Qos { id: 1, family: 4 }; 3];
    let grants = [make(&qos)];
    assert_eq!(
        dfc::reply(
            &mut b,
            Header::request(0, dfc::QUERY),
            Status::OK,
            Some(Sequence::new(&grants))
        ),
        Err(ServiceError::Value(0x10))
    );
    let list = [make(&[]); 2];
    let n = dfc::reply(
        &mut b,
        Header::request(0, dfc::QUERY),
        Status::OK,
        Some(Sequence::new(&list)),
    )
    .unwrap();
    b[n - 1] = 1;
    assert!(matches!(
        dfc::grants(parse(&b[..n])),
        Err(ServiceError::Wire(Error::Width(0x10)))
    ));
}
#[test]
fn outcome_rejects_mismatched_and_duplicate() {
    let req = Header::request(1, 42);
    let mut b = [0; 64];
    let n = qmi::respond(&mut b, req, Status::failure(33)).unwrap();
    assert_eq!(qmi::status(parse(&b[..n]), 42), Ok(Status::failure(33)));
    assert!(qmi::status(parse(&b[..n]), 43).is_err());
    assert!(qmi::respond(&mut b, req.response(), Status::OK).is_err());
    let mut w = Builder::new(&mut b, req.response()).unwrap();
    w.status(Status::OK).unwrap();
    w.status(Status::OK).unwrap();
    let n = w.finish().unwrap();
    assert_eq!(
        qmi::status(parse(&b[..n]), 42),
        Err(ServiceError::Wire(Error::Duplicate(2)))
    );
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Wide<'a>(&'a [u8]);
impl<'a> qmi::packed::Element<'a> for Wide<'a> {
    fn read(r: &mut qmi::packed::Reader<'a>) -> ServiceResult<Self> {
        Ok(Self(r.octets(300)?))
    }
    fn write(&self, w: &mut qmi::packed::Writer<'_>) -> ServiceResult<()> {
        w.octets(self.0, 300)
    }
}
#[test]
fn variable_fields_support_wide_counts() {
    let items = [Wide(&[0xbc; 258]), Wide(b"")];
    let mut b = [0; 600];
    let mut w = Builder::new(&mut b, Header::request(2, 7)).unwrap();
    Sequence::new(&items).write(&mut w, 1, 300).unwrap();
    qmi::packed::write(&mut w, 0x10, &items[0]).unwrap();
    let n = w.finish().unwrap();
    let msg = parse(&b[..n]);
    let bytes = msg.bytes(1).unwrap();
    assert_eq!(bytes[..4], [2, 0, 2, 1]);
    assert!(
        Sequence::<Wide<'_>>::parse(bytes, 1, 300)
            .unwrap()
            .iter()
            .eq(items)
    );
    assert_eq!(
        qmi::packed::read(msg.bytes(0x10).unwrap(), 0x10),
        Ok(items[0])
    );
    assert!(qmi::packed::read::<Wide<'_>>(bytes, 1).is_err());
}
proptest! {
 #[test]
 fn grant_vectors(ids in proptest::collection::vec((any::<u8>(),any::<u32>(),any::<u16>()),0..17)){
 let grants:Vec<_>=ids.iter().map(|&(id,bytes,sequence)|Grant{bearer:Bearer{id,..BEARER},bytes,sequence,qos:Sequence::new(&[])}).collect();
 let mut b=[0;512];let n=dfc::reply(&mut b,Header::request(1,dfc::QUERY),Status::OK,Some(Sequence::new(&grants))).unwrap();let list=dfc::grants(parse(&b[..n])).unwrap().1.unwrap();let decoded:Vec<_>=list.iter().map(|g|(g.bearer.id,g.bytes,g.sequence)).collect();prop_assert_eq!(decoded,ids);
 }
 #[test]
 fn nested_count_parser_is_exact(bytes in proptest::collection::vec(any::<u8>(),0..256)){
 if let Ok(list)=dfc::Grants::parse(&bytes,1,dfc::MAX){
 prop_assert_eq!(list.iter().count(),list.len());
 let mut b=[0;512];let mut w=Builder::new(&mut b,Header::request(1,7)).unwrap();list.write(&mut w,1,dfc::MAX).unwrap();let n=w.finish().unwrap();prop_assert_eq!(parse(&b[..n]).bytes(1).unwrap(),bytes.as_slice());
 }
 }
}
