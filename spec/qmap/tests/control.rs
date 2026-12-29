//! Native marker endianness, flow control and in-band DFC.
use hw::ByteSource;
use proptest::prelude::*;
use qmap::{
    Error, Mode,
    control::{self, Burst, Command, Flow, Header, Kind, Marker, Order, Traffic},
    dfc::{self, Body, Config, Grant, Indication, Packet},
};
fn command(b: &[u8]) -> Command<'_, [u8]> {
    Command::parse(Mode::Plain.parse(b).unwrap()).unwrap()
}
#[test]
fn flow_controls_have_network_order_and_echo_ack() {
    let f = Flow {
        enabled: false,
        family: 3,
        sequence: 0x2345,
        qos: 0x1020_3040,
    };
    let mut b = [0; 20];
    assert_eq!(f.write(7, 0x1122_3344, &mut b), Ok(20));
    assert_eq!(
        b,
        [
            0x80, 7, 0, 16, 1, 0, 0, 0, 0x11, 0x22, 0x33, 0x44, 3, 0, 0x23, 0x45, 0x10, 0x20, 0x30,
            0x40
        ]
    );
    let c = command(&b);
    assert_eq!(c.mux(), 7);
    assert_eq!(c.frame().wire().len(), 20);
    assert_eq!(c.data().len(), 8);
    assert_eq!(Flow::parse(c), Ok(f));
    let mut out = [0xaa; 20];
    assert_eq!(c.reply(Kind::Request, &mut out), Err(Error::Command));
    assert_eq!(c.reply(Kind::Ack, &mut out[..19]), Err(Error::Space));
    assert_eq!(out, [0xaa; 20]);
    for (kind, id) in [(Kind::Ack, 1), (Kind::Unsupported, 2), (Kind::Invalid, 3)] {
        assert_eq!(c.reply(kind, &mut out), Ok(20));
        let mut expected = b;
        expected[5] = id;
        assert_eq!(out, expected);
        assert_eq!(
            command(&out).reply(kind, &mut expected),
            Err(Error::Command)
        );
    }
    let enabled = Flow { enabled: true, ..f };
    enabled.write(9, 0, &mut b).unwrap();
    assert_eq!(b[4], 2);
    assert_eq!(Flow::parse(command(&b)), Ok(enabled));
}
#[test]
fn padded_v4_reply_strips_only_transport_trailer() {
    let b = [
        0x82, 33, 0, 12, 44, 0x8c, 0x23, 0x81, 0, 0, 0, 9, 1, 2, 0, 0, 0, 1, 0, 0, 0, 10, 0xab,
        0xcd,
    ];
    let c = Command::parse(Mode::DownlinkV4.parse(&b).unwrap()).unwrap();
    let h = Header {
        code: 44,
        kind: Kind::Request,
        version: 3,
        e: true,
        source: 0x123,
        extended: true,
        transaction: 9,
    };
    assert_eq!(c.header(), h);
    assert_eq!(h.bytes().unwrap(), b[4..12]);
    assert_eq!(c.data().field(0), Ok([1, 2]));
    let mut echo = [0; 16];
    assert_eq!(c.reply(Kind::Unsupported, &mut echo), Ok(16));
    assert_eq!(echo[5], 0x8e);
    echo[5] &= !3;
    assert_eq!(&echo, &b[..16]);
    assert_eq!(
        Header {
            source: 0x8000,
            ..h
        }
        .bytes(),
        Err(Error::Value)
    );
    assert_eq!(Header { version: 32, ..h }.bytes(), Err(Error::Value));
    assert_eq!(h.prepare(0, usize::MAX, &mut echo), Err(Error::Length));
}
#[test]
fn marker_traffic_uses_opposite_order() {
    let h = Header {
        e: true,
        extended: true,
        source: 1,
        ..Header::request(control::START, 7)
    };
    let burst = Burst {
        sequence: 1,
        bytes: 770,
        packets: 2,
        flows: 1,
    };
    let flow = Traffic {
        mux: 0x12,
        flow: 23,
        bytes: 770,
        packets: 2,
    };
    let mut b = [0; 44];
    for order in [Order::Little, Order::Big] {
        let n = burst.write(255, h, order, &[flow], &mut b).unwrap();
        assert_eq!(n, 44);
        assert_eq!(b[4], 7);
        let Marker::Start(got, list) = Marker::parse(command(&b), order).unwrap() else {
            panic!()
        };
        assert_eq!(got, burst);
        assert_eq!(list.len(), 1);
        assert_eq!(list.get(0), Some(flow));
        assert_eq!(list.get(1), None);
        if order == Order::Little {
            assert_eq!(b[16..20], [2, 3, 0, 0]);
            assert_eq!(b[36..40], [0, 0, 3, 2]);
        }
        let other = match order {
            Order::Big => Order::Little,
            Order::Little => Order::Big,
        };
        assert!(matches!(
            Marker::parse(command(&b), other),
            Err(Error::Length)
        ));
        let n = burst.write(255, h, order, &[], &mut b).unwrap();
        let Marker::Start(got, list) = Marker::parse(command(&b[..n]), order).unwrap() else {
            panic!()
        };
        assert_eq!(got, burst);
        assert!(list.is_empty());
        let n = control::end(255, Header::request(control::END, 7), order, 1, &mut b).unwrap();
        assert_eq!(n, 16);
        assert!(matches!(
            Marker::parse(command(&b[..n]), order),
            Ok(Marker::End(1))
        ));
    }
    assert_eq!(
        burst.write(0, h, Order::Big, &[flow; 2], &mut b),
        Err(Error::Length)
    );
    assert_eq!(
        control::end(0, h, Order::Big, 0, &mut b),
        Err(Error::Command)
    );
}
const G: Grant = Grant {
    bytes: 1234,
    received: Some(345),
    bidirectional: true,
};
const CONFIG: Config = Config {
    endpoint: 5,
    interface: 17,
    link: true,
};
#[test]
fn dfc_indication_wire() {
    let p = Packet::request(
        8,
        5,
        Body::Indication(Indication {
            bearer: 3,
            sequence: 0xcdef,
            status: 2,
            link: Some(true),
            low_latency: false,
            grant: G,
        }),
    );
    let mut b = [0; dfc::MAX];
    assert_eq!(p.write(&mut b), Ok(32));
    assert_eq!(
        b,
        [
            0x80, 8, 0, 28, 11, 0, 0, 0, 0, 0, 0, 5, 1, 0, 0xcd, 0xef, 0, 7, 3, 5, 0, 0, 4, 0xd2,
            0, 0, 1, 0x59, 0, 0, 0, 0
        ]
    );
    assert_eq!(Packet::parse(command(&b)), Ok(p));
    let mut reply = b;
    command(&b).reply(Kind::Ack, &mut reply).unwrap();
    assert!(Packet::parse(command(&reply)).unwrap().answers(p));
    b[12] = 2;
    assert_eq!(Packet::parse(command(&b)), Err(Error::Value));
}
#[test]
fn configuration_query_and_marker_reply_matching() {
    for (body, response) in [
        (Body::Configure(CONFIG), Body::Configure(CONFIG)),
        (Body::Configure(CONFIG), Body::Status(dfc::CONFIG)),
        (Body::Query(7), Body::Reply(7, None)),
        (Body::Query(7), Body::Reply(7, Some(G))),
        (Body::End(3, 0x7bca), Body::End(3, 0x7bca)),
    ] {
        let request = Packet::request(3, 4, body);
        let response = Packet {
            kind: Kind::Ack,
            body: response,
            ..request
        };
        assert!(response.answers(request));
        assert!(!request.answers(response));
        for p in [
            request,
            response,
            Packet {
                kind: Kind::Invalid,
                body: Body::Status(body.code()),
                ..request
            },
        ] {
            let mut b = [0xa5; dfc::MAX];
            assert_eq!(p.write(&mut b[..p.size() - 1]), Err(Error::Space));
            assert_eq!(b, [0xa5; dfc::MAX]);
            let n = p.write(&mut b).unwrap();
            assert_eq!(Packet::parse(command(&b[..n])), Ok(p));
            if p.kind != Kind::Request {
                assert!(p.answers(request));
            }
        }
        assert!(
            !Packet {
                transaction: 5,
                ..response
            }
            .answers(request)
        );
        assert!(!Packet { mux: 2, ..response }.answers(request));
    }
    let req = Packet::request(1, 2, Body::Query(8));
    for body in [
        Body::Reply(7, None),
        Body::Status(dfc::QUERY),
        Body::End(8, 1),
    ] {
        assert!(
            !Packet {
                kind: Kind::Ack,
                body,
                ..req
            }
            .answers(req)
        );
    }
}
#[test]
fn malformed_command_rejected() {
    assert!(matches!(
        Command::parse(Mode::Plain.parse(&[0, 1, 0, 1, 0]).unwrap()),
        Err(Error::Command)
    ));
    assert!(matches!(
        Command::parse(Mode::Plain.parse(&[128, 1, 0, 1, 0]).unwrap()),
        Err(Error::Short)
    ));
    let mut out = [0; 64];
    let n = Header::request(dfc::QUERY, 7)
        .write(1, &[1; 21], &mut out)
        .unwrap();
    assert_eq!(Packet::parse(command(&out[..n])), Err(Error::Length));
    let n = Header::request(dfc::QUERY, 7)
        .write(1, &[1; 9], &mut out)
        .unwrap();
    assert_eq!(Packet::parse(command(&out[..n])), Err(Error::Command));
    let p = Packet::request(0, 0, Body::Reply(0, None));
    assert_eq!(p.write(&mut out), Err(Error::Command));
}
proptest! {
 #[test]fn dfc_indications(mux in any::<u8>(),bearer in any::<u8>(),status in 0..8u8,sequence in any::<u16>(),link in any::<Option<bool>>(),bytes in any::<u32>(),received in any::<Option<u32>>(),bidirectional in any::<bool>(),transaction in any::<u32>()){
 let p=Packet::request(mux,transaction,Body::Indication(Indication{bearer,sequence,status,link,low_latency:bearer&1!=0,grant:Grant{bytes,received,bidirectional}}));
 let mut v5=[0;dfc::MAX+4];prop_assert_eq!(p.write_v5(&mut v5),Ok(p.size_v5()));prop_assert_eq!(Packet::parse_v5(&v5),Ok(p));
 prop_assert_eq!(v5[0],0xc0);prop_assert!(Mode::V5.parse(&v5).is_err());
 let mut out=[0;dfc::MAX];p.write(&mut out).unwrap();prop_assert_eq!(Packet::parse(command(&out)),Ok(p));
 }
}

#[test]
fn qmi_dfc_ack_control() {
    let mut raw = [0; dfc::Event::SIZE];
    for trigger in [dfc::Trigger::Disable, dfc::Trigger::Threshold] {
        let e = dfc::Event {
            mux: 6,
            transaction: 0x1234_5678,
            bearer: 2,
            sequence: 0x3456,
            trigger,
        };
        assert_eq!(e.write(&mut raw), Ok(20));
        assert_eq!(
            raw,
            [
                128,
                6,
                0,
                16,
                4,
                0,
                0,
                0,
                0x12,
                0x34,
                0x56,
                0x78,
                2,
                trigger as u8,
                0x34,
                0x56,
                0,
                0,
                0,
                2
            ]
        );
        assert_eq!(dfc::Event::parse(command(&raw)), Ok(e));
        raw[13] = 3;
        assert_eq!(dfc::Event::parse(command(&raw)), Err(Error::Value));
    }
}

#[test]
fn a_v5_command_keeps_its_length_and_rejects_other_framing() {
    let p = Packet {
        mux: 7,
        transaction: 9,
        kind: Kind::Ack,
        body: Body::End(5, 0x1234),
    };
    let mut b = [0; 28];
    assert_eq!(p.write_v5(&mut b[..27]), Err(Error::Space));
    assert_eq!(p.write_v5(&mut b), Ok(28));
    assert_eq!(b[..8], [0xc0, 7, 0, 20, 4, 0, 0, 0]);
    assert_eq!(b[8..12], [13, 1, 0, 0]);
    assert_eq!(Packet::parse_v5(&b), Ok(p));
    for n in 0..b.len() {
        assert!(Packet::parse_v5(&b[..n]).is_err());
    }
    b[4] = 2;
    assert_eq!(Packet::parse_v5(&b), Err(Error::Extension));
    b[0] = 0x80;
    assert_eq!(Packet::parse_v5(&b), Err(Error::Mode));
}

#[test]
fn pending_bytes_in_both_orders() {
    let v = control::Pending {
        sequence: 1,
        burst: 2,
        row: 0x0a0b_0c0d,
        flow: 4,
    };
    let h = Header::request(control::PENDING_BYTES, 0);
    let mut b = [0; 32];
    for (order, row) in [
        (Order::Little, [13, 12, 11, 10]),
        (Order::Big, [10, 11, 12, 13]),
    ] {
        assert_eq!(v.write(3, h, order, &mut b), Ok(28));
        assert_eq!(b[20..24], row);
        assert_eq!(control::Pending::parse(command(&b[..28]), order), Ok(v));
    }
    b[3] = 20;
    assert_eq!(
        control::Pending::parse(command(&b[..24]), Order::Little),
        Err(Error::Short)
    );
    assert_eq!(
        v.write(3, Header::request(control::START, 0), Order::Little, &mut b),
        Err(Error::Command)
    );
}
