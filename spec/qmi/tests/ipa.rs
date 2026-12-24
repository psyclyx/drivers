//! Embedded IPA control and statistics wire interoperability.
use proptest::prelude::*;
use qmi::{
    Builder, Error, Header, Kind, Message, ServiceError, Status,
    ipa::{
        self, Bounds, Init, Ready, Registration, Span,
        control::{self, Clear, Config, Endpoint, Endpoints},
        stats::{self, Data, Group, Quota, Quotas, Request},
    },
    packed::{Record, Words},
};
#[test]
fn memory_contract_and_pending_reply() {
    let p = Bounds {
        start: 0x1220,
        end: 4,
    };
    let req = Init {
        platform: Some(3),
        headers: Some(Bounds {
            start: 0x1234,
            end: 0x1433,
        }),
        route_v4: Some(p),
        route_v6: Some(p),
        filter_v4: Some(0x80),
        filter_v6: Some(0x90),
        memory: Some(Span {
            start: 0x1500,
            size: 64,
        }),
        destination: Some(7),
        skip: Some(false),
        contexts: Some(p),
        compression: Some(p),
        hashed_route_v4: Some(p),
        hashed_route_v6: Some(p),
        hashed_filter_v4: Some(1),
        hashed_filter_v6: Some(2),
        quota: Some(3),
        quota_size: Some(4),
        drops: Some(5),
        drops_size: Some(6),
    };
    let mut buf = [0xa5; 169];
    let n = req.write(&mut buf, 17).unwrap();
    assert_eq!(n, 169);
    assert_eq!(
        &buf[..25],
        &[
            0, 17, 0, 0x21, 0, 162, 0, 16, 4, 0, 3, 0, 0, 0, 17, 8, 0, 0x34, 0x12, 0, 0, 0x33,
            0x14, 0, 0
        ]
    );
    let msg = Message::parse(&buf).unwrap();
    assert_eq!(Init::parse(msg), Ok(req));
    assert_eq!(msg.u8(0x18), Ok(0));
    assert_eq!(msg.u32(0x22), Ok(6));
    let ready = Ready {
        control: Some(3),
        default: Some(4),
        pending: Some(true),
        ..Ready::OK
    };
    let mut out = [0; 32];
    let n = ready.write(&mut out, msg.header).unwrap();
    assert_eq!(n, out.len());
    let reply = Message::parse(&out).unwrap();
    assert_eq!(Ready::parse(reply), Ok(ready));
    assert!(reply.header.matches(msg.header));
    assert!(ready.write(&mut out, msg.header.response()).is_err());
}
#[test]
fn initialization_and_notifications() {
    let mut b = [0; 48];
    let r = Registration {
        complete: Some(true),
        quota: Some(false),
        mhi: Some(false),
        endpoints: Some(true),
        bandwidth: Some(true),
    };
    let n = r.write(&mut b, 0x3344).unwrap();
    assert_eq!(n, 27);
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(Registration::parse(msg), Ok(r));
    let h = msg.header;
    let n = ipa::respond(&mut b, h, Status::OK).unwrap();
    assert_eq!(
        ipa::status(Message::parse(&b[..n]).unwrap(), ipa::REGISTER),
        Ok(Status::OK)
    );
    let n = ipa::init::loaded(&mut b, 1, true).unwrap();
    assert_eq!(&b[..n], &[0, 1, 0, 0x35, 0, 4, 0, 1, 1, 0, 1]);
    assert_eq!(
        ipa::init::load_status(Message::parse(&b[..n]).unwrap()),
        Ok(true)
    );
    b[10] = 2;
    assert_eq!(
        ipa::init::load_status(Message::parse(&b[..n]).unwrap()),
        Ok(true)
    );
    let n = ipa::init::complete(&mut b, 2, Status::OK).unwrap();
    assert_eq!(&b[..n], &[4, 2, 0, 0x22, 0, 7, 0, 2, 4, 0, 0, 0, 0, 0]);
    assert_eq!(
        ipa::init::completion(Message::parse(&b[..n]).unwrap()),
        Ok(Status::OK)
    );
}
/// A restarted SM4350 modem sends bytes that it has not initialized.
#[test]
fn flags_are_set_by_any_value() {
    let mut b = [0; 48];
    let mut w = Builder::new(&mut b, Header::request(1, ipa::REGISTER)).unwrap();
    for (tag, value) in [(0x10, 0xa5), (0x11, 0), (0x12, 0xff), (0x7f, 9)] {
        w.u8(tag, value).unwrap();
    }
    let n = w.finish().unwrap();
    assert_eq!(
        Registration::parse(Message::parse(&b[..n]).unwrap()),
        Ok(Registration {
            complete: Some(true),
            quota: Some(false),
            mhi: Some(true),
            ..Default::default()
        })
    );
}
#[test]
fn reject_unknown_required_duplicate_and_odd_fields() {
    let mut b = [0; 64];
    for (tag, data) in [
        (1, &[][..]),
        (0x11, &[0; 7]),
        (0x18, &[1, 0]),
        (0x17, &[0; 3]),
        (0x10, &[0; 4]),
    ] {
        let mut w = Builder::new(&mut b, Header::request(1, ipa::INIT)).unwrap();
        w.u32(0x10, 3).unwrap();
        w.bytes(tag, data).unwrap();
        let n = w.finish().unwrap();
        assert!(Init::parse(Message::parse(&b[..n]).unwrap()).is_err());
    }
    let mut w = Builder::new(&mut b, Header::request(1, ipa::INIT)).unwrap();
    w.u32(0x90, 4).unwrap();
    let n = w.finish().unwrap();
    assert_eq!(
        Init::parse(Message::parse(&b[..n]).unwrap()),
        Ok(Init::default())
    );
}
#[test]
fn config_enable_release_and_announcement() {
    let cfg = Config {
        peripheral: Some(2),
        deaggregation: Some(false),
        frame: Some(2048),
        downlink_buffer: Some(1024),
        ..Default::default()
    };
    let mut b = [0; 128];
    let n = cfg.write(&mut b, 12).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.u32(0x1e), Ok(1024));
    assert_eq!(Config::parse(msg), Ok(cfg));
    for request in [
        Clear::Enable {
            id: 22,
            sources: 0x8000_0001,
            throttle: Some(false),
        },
        Clear::Release(22),
    ] {
        let n = request.write(&mut b, 14).unwrap();
        let msg = Message::parse(&b[..n]).unwrap();
        assert_eq!(Clear::parse(msg), Ok(request));
    }
    let ep = Endpoint {
        interconnect: 4,
        kind: 2,
        id: 10,
        state: 1,
    };
    let n = control::announce(&mut b, 5, Endpoints::new(&[ep, ep])).unwrap();
    let msg = Message::parse(&b[..n]).unwrap();
    assert_eq!(msg.header.kind, Kind::Indication);
    assert_eq!(control::endpoints(msg).unwrap().get(1), Some(ep));
    b[n - 4] = 1;
    assert!(control::endpoints(Message::parse(&b[..n]).unwrap()).is_err());
}
#[test]
fn maximum_stats_reply_and_overflow() {
    let src = stats::Pipe {
        index: 6,
        ipv4_packets: 1,
        ipv4_bytes: 123,
        ipv6_packets: 2,
        ipv6_bytes: 0x1234_5678_9abc_def0,
    };
    let rule = stats::Rule {
        index: 2,
        packets: u64::MAX,
    };
    let sources = [src; 20];
    let rules = [rule; 64];
    let data = Data::Counters(stats::Counters {
        group: Some(Group::Pipes),
        uplink: Some(stats::Pipes::new(&sources)),
        downlink: Some(stats::Pipes::new(&sources)),
        rules: Some(stats::Rules::new(&rules)),
    });
    let response = stats::Response {
        status: Status::OK,
        data,
    };
    let mut out = [0; 2241];
    let req = Header::request(19, ipa::STATS);
    let n = response.write(&mut out, req).unwrap();
    assert_eq!(n, out.len());
    let msg = Message::parse(&out).unwrap();
    let reply = stats::Response::parse(msg).unwrap();
    let Data::Counters(counters) = reply.data else {
        panic!()
    };
    assert_eq!(counters.uplink.unwrap().get(19), Some(src));
    assert_eq!(counters.downlink.unwrap().get(20), None);
    assert_eq!(counters.rules.unwrap().get(63), Some(rule));
    assert_eq!(
        response.write(&mut out[..n - 1], req),
        Err(ServiceError::Wire(Error::Space))
    );
    assert!(
        response
            .write(&mut out, Header::request(1, ipa::CLIENTS))
            .is_err()
    );
}
#[test]
fn apn_and_client_counters() {
    let mut bytes = [0; 3602];
    let stats = stats::Client {
        id: 7,
        pipe: 4,
        uplink_v4: 1234,
        downlink_v6_packets: 55,
        ..Default::default()
    };
    let clients = [stats; 64];
    let response = stats::Response {
        status: Status::OK,
        data: Data::Clients(Some(stats::Clients::new(&clients))),
    };
    let n = response
        .write(&mut bytes, Header::request(2, ipa::CLIENTS))
        .unwrap();
    assert_eq!(n, 3602);
    let msg = Message::parse(&bytes).unwrap();
    let Data::Clients(Some(list)) = stats::Response::parse(msg).unwrap().data else {
        panic!()
    };
    assert_eq!(list.get(31), Some(stats));
    let network = stats::Network {
        mux: 8,
        downlink_bytes: 4567,
        ..Default::default()
    };
    let networks = [network; 8];
    let reply = stats::Response {
        status: Status::OK,
        data: Data::Networks(Some(stats::Networks::new(&networks))),
    };
    let n = reply
        .write(&mut bytes, Header::request(4, ipa::APN))
        .unwrap();
    assert_eq!(n, 306);
    let Data::Networks(Some(list)) = stats::Response::parse(Message::parse(&bytes[..n]).unwrap())
        .unwrap()
        .data
    else {
        panic!()
    };
    assert_eq!(list.get(7), Some(network));
}
#[test]
fn stats_control_and_indications() {
    let quota = Quota {
        mux: 5,
        megabytes: 0x11_2233_4455,
    };
    let mut bytes = [0; 128];
    for req in [
        Request::Read(Group::Rules, Some(true)),
        Request::Networks(None),
        Request::Networks(Some(Words::new(&[1, 3]))),
        Request::Quotas(Quotas::new(&[quota])),
        Request::Stop,
        Request::Enable(true),
        Request::Clients {
            id: u32::MAX,
            pipe: 3,
            reset: Some(false),
        },
    ] {
        let n = req.write(&mut bytes, 4).unwrap();
        let msg = Message::parse(&bytes[..n]).unwrap();
        assert_eq!(msg.header.id, req.id());
        let mut encoded = [0; 128];
        assert_eq!(Request::parse(msg).unwrap().write(&mut encoded, 4), Ok(n));
        assert_eq!(&encoded[..n], &bytes[..n]);
    }
    let n = quota.indicate(&mut bytes, 2).unwrap();
    assert_eq!(n, 22);
    let msg = Message::parse(&bytes[..n]).unwrap();
    assert_eq!(Quota::reached(msg), Ok(quota));
    assert_eq!(
        msg.bytes(1).unwrap(),
        [5, 0, 0, 0, 0x55, 0x44, 0x33, 0x22, 0x11, 0, 0, 0]
    );
    assert!(
        Request::Networks(Some(Words::new(&[0; 9])))
            .write(&mut bytes, 1)
            .is_err()
    );
}
#[test]
fn counted_array_exact_width_and_bounds() {
    let mut bytes = [0; 1036];
    let values = [17u32; 256];
    let mut w = Builder::new(&mut bytes, Header::request(1, 0x30)).unwrap();
    Words::new(&values).write(&mut w, 0x10, 256).unwrap();
    assert_eq!(w.finish(), Ok(bytes.len()));
    let msg = Message::parse(&bytes).unwrap();
    let raw = msg.bytes(0x10).unwrap();
    assert_eq!(raw[..2], [0, 1]);
    assert_eq!(Words::parse(raw, 0x10, 256).unwrap().get(255), Some(17));
    assert!(Words::parse(raw, 0x10, 255).is_err());
    assert!(Words::parse(&raw[..raw.len() - 1], 0x10, 256).is_err());
    assert!(Words::parse(&[], 1, 1).is_err());
    assert!(Words::parse(&[0], 1, 1).unwrap().is_empty());
    assert!(Words::parse(&[2, 0, 0, 0, 0], 1, 2).is_err());
}
proptest! {
#[test]
fn quota_record(mux in any::<u32>(),megabytes in any::<u64>()){
let expected=Quota{mux,megabytes};
let mut buf=[0;12];
expected.write(&mut buf,1).unwrap();
prop_assert_eq!(&buf[..4],&mux.to_le_bytes());
prop_assert_eq!(&buf[4..],&megabytes.to_le_bytes());
prop_assert_eq!(Quota::read(&buf,1),Ok(expected));
}
}
