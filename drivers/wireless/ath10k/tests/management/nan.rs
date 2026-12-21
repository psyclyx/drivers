//! Wi-Fi Aware service discovery over CE3 and CE2.
use super::{
    Event, Fault, Inject, Invalid, Owner, PEER, R, Rx, Scratch, Sleep, Triggers, Wait,
    assert_clean, full_world, us, wake,
};
use ath10k::{
    Unsupported,
    htt::Format,
    wmi::{
        nan::{self, Cluster, Kind, Operation as Op, Reply, Service, Session},
        wake::{Payload, Report},
    },
};
use hw::ByteSource;
use proptest::prelude::*;
use qca_fw::wmi::Writer;

const EVENT: u32 = 0x28001;
pub(super) const ENABLE: Op<'static> = Op::Enable(Cluster {
    range: [9, 512],
    preference: 42,
    five_ghz: true,
});
pub(super) const SERVICE: Service<'static> = Service {
    name: "test.device",
    ttl: 25,
    period: 2,
};

impl Owner {
    pub(super) fn discovery(&mut self, op: Op<'_>) {
        self.command(self.mlme.nan().request(op));
    }
    pub(super) fn restricted(fault: Inject) -> Self {
        let (s, mut c, mut fw, mut plane) = full_world();
        s.with_device(|m, _| m.inject(fault));
        let mut memory = Scratch::new();
        s.run(c.start(&s, &mut fw, &mut plane, &mut memory.workspace(), |_| Ok(())))
            .unwrap();
        let mlme = fw.management().unwrap();
        Self {
            s,
            c,
            _fw: fw,
            plane,
            mlme,
            memory,
        }
    }
}

fn event(code: u16, txn: u16, id: u16, body: &[u8]) -> Vec<u8> {
    let mut msg = vec![];
    for field in [code * 16 + 1, body.len() as u16 + 8, id, txn] {
        msg.extend_from_slice(&field.to_le_bytes());
    }
    msg.extend_from_slice(body);
    let mut bytes = vec![0xcc; 2048];
    let mut w = Writer::command(&mut bytes, EVENT).unwrap();
    w.words(258, &[msg.len() as u32]).unwrap();
    w.push(17, &msg).unwrap();
    let n = w.finish();
    bytes.truncate(n);
    bytes
}

#[test]
fn capability_gate_namespaces_and_limits() {
    let mut t = Owner::restricted(Inject::NoNan);
    assert_eq!(
        t.issue(t.mlme.nan().request(ENABLE)),
        Err(Unsupported::Service(52).into())
    );
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1]));
    let mut t = Owner::station();
    assert_eq!(
        t.issue(t.mlme.nan().request(Op::Subscribe(SERVICE))),
        Err(Invalid::State.into())
    );
    t.discovery(Op::Capabilities);
    assert_eq!(t.mlme.nan().limits().unwrap().subscriptions, 3);
    t.discovery(ENABLE);
    t.discovery(Op::Publish(SERVICE, b"answer"));
    let publication = t.mlme.nan().last().unwrap();
    assert_eq!(
        publication,
        Session {
            kind: Kind::Publish,
            id: 1
        }
    );
    t.discovery(Op::Subscribe(SERVICE));
    let subscription = t.mlme.nan().last().unwrap();
    assert_eq!(
        subscription,
        Session {
            kind: Kind::Subscribe,
            id: 1
        }
    );
    t.s.with_device(|m, _| {
        let d = &m.radio().nan;
        assert_eq!(d.cluster, Some(([9, 512], 42, true)));
        assert_eq!(d.publications[&1].information, b"answer");
        assert_eq!(d.subscriptions[&1].name, SERVICE.name.as_bytes());
    });
    t.discovery(Op::Publish(SERVICE, b""));
    assert_eq!(
        t.issue(t.mlme.nan().request(Op::Publish(SERVICE, b"x"))),
        Err(Invalid::State.into())
    );
    t.discovery(Op::Cancel(publication));
    assert!(!t.mlme.nan().active(publication));
    assert!(t.mlme.nan().active(subscription));
    assert_eq!(t.mlme.nan().count(Kind::Publish), 1);
    t.discovery(Op::Disable);
    assert_eq!(t.mlme.nan().count(Kind::Publish), 0);
    assert_eq!(t.mlme.nan().count(Kind::Subscribe), 0);
    assert_eq!(t.mlme.nan().last(), None);
    t.teardown();
}

#[test]
fn rejections_and_pending_identity_survive_cancellation() {
    let mut t = Owner::new();
    t.fault(Inject::Status(9));
    let old = t.mlme.nan().request(ENABLE);
    assert_eq!(t.issue(old), Err(Fault::Rejected(EVENT, 9).into()));
    assert!(!t.mlme.nan().enabled());
    assert_eq!(t.issue(old), Err(Invalid::State.into()));
    t.fault(Inject::DropEvent(EVENT));
    let issue = t.mlme.nan().request(ENABLE);
    assert!(
        t.s.run_within(
            us(25),
            t.mlme
                .issue(&mut t.c, &t.s, issue, &mut t.memory.workspace(), |_| Ok(()))
        )
        .is_none()
    );
    assert_eq!(t.mlme.pending(), Some(Wait::Wmi(EVENT)));
    assert_eq!(t.issue(issue), Err(Invalid::Pending.into()));
    for (code, txn) in [(23, 1), (25, 2), (10, 2)] {
        t.mlme
            .observe(Rx::Wmi(&event(code, txn, 1, &[0; 4])))
            .unwrap();
        assert_eq!(t.mlme.pending(), Some(Wait::Wmi(EVENT)));
        assert!(!t.mlme.nan().enabled());
    }
    t.fault(Inject::None);
    t.s.with_device(|m, cx| m.event(cx, &event(23, 2, 0, &[0; 4])));
    t.s.run(t.mlme.finish(&mut t.c, &t.s, &mut t.memory.rx, |_| Ok(())))
        .unwrap();
    assert!(t.mlme.nan().enabled());
    t.s.with_device(|m, _| assert_eq!(m.radio().commands, [1, EVENT, EVENT]));
    t.discovery(Op::Subscribe(SERVICE));
    let session = t.mlme.nan().last().unwrap();
    t.fault(Inject::Status(20));
    assert_eq!(
        t.issue(t.mlme.nan().request(Op::Cancel(session))),
        Err(Fault::Rejected(EVENT, 20).into())
    );
    assert!(t.mlme.nan().active(session));
    t.fault(Inject::None);
    t.discovery(Op::Cancel(session));
    t.discovery(Op::Disable);
}

#[test]
fn autonomous_matches_and_sleep_expiration() {
    let mut t = Owner::station();
    t.discovery(ENABLE);
    t.discovery(Op::Subscribe(SERVICE));
    let s = t.mlme.nan().last().unwrap();
    t.s.with_device(|m, cx| assert!(m.nan_match(cx, s.id, 7, PEER.mac, b"value")));
    let mut matched = false;
    t.s.run(t.mlme.issue(
        &mut t.c,
        &t.s,
        R::Echo(4),
        &mut t.memory.workspace(),
        |frame| {
            if let Rx::Wmi(bytes) = frame
                && let Event::Nan(nan::Event::Match(found)) = Event::parse(bytes)?
            {
                assert_eq!(
                    (found.handle, found.instance, found.peer),
                    (s.id, 7, PEER.mac)
                );
                assert_eq!(found.information, b"value");
                matched = true;
            }
            Ok(())
        },
    ))
    .unwrap();
    assert!(matched);
    t.command(R::Wake(1, Triggers::NAN, true));
    t.suspend(Sleep::Wireless).unwrap();
    t.s.with_device(|m, cx| assert!(m.nan_expire(cx, s.id, Some(1))));
    t.resume().unwrap();
    t.poll().unwrap();
    assert!(!t.mlme.nan().active(s));
    assert!(t.mlme.nan().enabled());
    t.command(R::Wake(1, Triggers::NAN, false));
    t.discovery(Op::Disable);
    t.teardown();
    assert_clean(&t.s);
}

#[test]
fn packed_fields_and_malformed_extensions() {
    let cluster = event(
        16,
        0,
        0,
        &[
            0, 48, 6, 0, 2, 3, 4, 5, 6, 7, 2, 48, 6, 0, 0x50, 0x6f, 0x9a, 1, 2, 3,
        ],
    );
    let Event::Nan(nan::Event::Cluster(changes)) = Event::parse(&cluster).unwrap() else {
        panic!()
    };
    assert_eq!(changes.local.unwrap().0, [2, 3, 4, 5, 6, 7]);
    assert_eq!(changes.joined.unwrap().0, [0x50, 0x6f, 0x9a, 1, 2, 3]);
    for n in 0..cluster.len() {
        assert!(Event::parse(&cluster[..n]).is_err());
    }
    for i in [4, 6, 8, 12, 14, 16, 18, 26, 36] {
        let mut b = cluster.clone();
        b[i] ^= 1;
        assert!(Event::parse(&b).is_err(), "{i}");
    }
    let mut peer = vec![0; 8];
    let mac = [2, 32, 6, 0, 2, 1, 1, 1, 1, 1];
    peer.extend_from_slice(&mac);
    peer.extend_from_slice(&mac);
    assert!(Event::parse(&event(13, 0, 1, &peer)).is_err());
    assert!(Event::parse(&event(13, 0, 1, &[0; 8])).is_err());
    assert!(Event::parse(&event(34, 0, 0, &[0; 32])).is_err());
    assert!(Event::parse(&event(4, 0, 0, &[0; 4])).is_err());
    assert!(Event::parse(&event(4, 0, 256, &[0; 4])).is_err());
    let mut enabled = event(23, 42, 0, &[0; 4]);
    enabled.extend_from_slice(&[
        16, 0, 18, 0, 12, 0, 253, 2, 4, 0, 0, 0, 1, 0, 0, 0, 3, 0, 0, 0,
    ]);
    let Event::Nan(nan::Event::Response(r)) = Event::parse(&enabled).unwrap() else {
        panic!()
    };
    assert_eq!((r.status, r.reply), (1, Reply::Enabled(Some((4, 3)))));
    enabled[32] = 8;
    assert!(Event::parse(&enabled).is_err());
}

#[test]
fn preflight_and_odd_length_command() {
    let mut b = [0xff; 2048];
    let m = R::Nan(0x1234, ENABLE);
    let n = m.encode(&mut b, Format::Native).unwrap();
    assert_eq!(&b[16..24], &[0x61, 1, 30, 0, 0, 0, 0x34, 0x12]);
    assert_eq!(
        &b[24..46],
        &[
            15, 16, 2, 0, 9, 0, 16, 16, 2, 0, 0, 2, 14, 16, 1, 0, 42, 6, 16, 1, 0, 1
        ]
    );
    assert_eq!(&b[46..48], &[0, 0]);
    assert!(m.encode(&mut b[..n - 1], Format::Native).is_err());
    for op in [
        Op::Publish(SERVICE, &[1; 1025]),
        Op::Subscribe(Service { ttl: 0, ..SERVICE }),
        Op::Subscribe(Service {
            period: 3,
            ..SERVICE
        }),
        Op::Subscribe(Service {
            name: "",
            ..SERVICE
        }),
        Op::Subscribe(Service {
            name: "test_bad",
            ..SERVICE
        }),
        Op::Enable(Cluster {
            range: [42, 3],
            preference: 42,
            five_ghz: false,
        }),
    ] {
        assert_eq!(
            R::Nan(1, op).encode(&mut b, Format::Native),
            Err(Invalid::Parameter.into())
        );
    }
}

proptest! {
    #[test]
    fn command_extent(name in "[A-Za-z.-]{1,255}", info in proptest::collection::vec(any::<u8>(),0..=1024), txn in any::<u16>()) {
        let op=Op::Publish(Service{name:&name,..SERVICE},&info);
        let mut b=[0xcc;2048];
        let n=R::Nan(txn,op).encode(&mut b,Format::Native).unwrap();
        let extent=28+name.len()+if info.is_empty(){0}else{4+info.len()};
        prop_assert_eq!(b.u32_at(8),extent as u32);
        prop_assert_eq!(n,32+extent.next_multiple_of(4));
        prop_assert_eq!(b.u16_at(22),txn);
        prop_assert_eq!(b.u32_at(28),11);
        prop_assert_eq!(&b[36..36+name.len()],name.as_bytes());
        prop_assert!(b[16+extent..n-16].iter().all(|v|*v==0));
        prop_assert!(b[n..].iter().all(|v|*v==0xcc));
    }
    #[test]
    fn wake_and_standalone_agree(info in proptest::collection::vec(any::<u8>(),0..=255), id in 1u16..=255) {
        let mut body = vec![0;8];
        body.extend_from_slice(&[4,0,info.len() as u8,0]);
        body.extend_from_slice(&info);
        body.extend_from_slice(&[2,32,6,0,2,3,4,5,6,7]);
        let standalone=event(13,0,id,&body);
        let wrapped=wake::packet(28,&standalone[4..]);
        prop_assert_eq!(Report::parse(&wrapped).unwrap().payload,Some(Payload::Event(Event::parse(&standalone).unwrap())));
    }
    #[test]
    fn malformed_wire_never_panics(code in 0u16..40, raw in any::<u16>(), data in proptest::collection::vec(any::<u8>(),0..256)) {
        let m=event(code,1,raw,&data);
        let r=Event::parse(&m);
        let packet=wake::packet(28,&m[4..]);
        prop_assert_eq!(r.is_ok(),Report::parse(&packet).is_ok());
    }
}
