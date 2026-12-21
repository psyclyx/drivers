//! Versioned session wires, flow and data configuration.
use proptest::prelude::*;
use uci::{
    Command, Error, Frame, Frames, Id, Kind, Message, Notice, Peer, Reply, Response, Tlv,
    data::Data,
    ranging::Address::{Extended, Short},
    response::{DeviceInfo, Tlvs},
    session::{
        Allocation, Flow, Member, Multicast, Phase, Schedule, State, Status, Version, members,
    },
};

fn event(group: u8, opcode: u8, payload: &[u8]) -> Message<'_> {
    Message {
        id: Id {
            kind: Kind::Notification,
            group,
            opcode,
        },
        payload,
    }
}

#[test]
fn version_and_limits() {
    let caps = Tlvs::parse(&[2, 1, 2, 3, 2, 0x13, 2, 5, 1]).unwrap();
    for (uci, version, limit) in [
        (0x1001, Version::V1, 261),
        (0x2002, Version::V2, 515),
        (3, Version::V2, 515),
    ] {
        let info = DeviceInfo {
            uci,
            mac: 0,
            phy: 0,
            test: 0,
            vendor: &[],
        };
        assert_eq!(info.version(), version);
        assert_eq!(version.data_limit(caps.clone()), Ok(limit));
        assert_eq!(version.data_limit(Tlvs::parse(&[0]).unwrap()), Ok(255));
    }
    for bad in [
        &[1, 1, 2, 0, 0][..],
        &[1, 1, 1, 8],
        &[2, 1, 2, 1, 0, 1, 2, 1, 0],
    ] {
        assert!(Version::V2.data_limit(Tlvs::parse(bad).unwrap()).is_err());
    }
}

#[test]
fn one_credit_per_packet() {
    let mut flow = Flow::new(3);
    let grant = Notice::Credit {
        token: 3,
        available: true,
    };
    let state = |state| Notice::Session {
        token: 3,
        state,
        reason: 1,
    };
    assert!(flow.update(&grant).unwrap());
    assert_eq!(flow.state(), State::Init);
    assert!(!flow.available());
    assert!(flow.update(&state(2)).unwrap());
    assert!(flow.take());
    assert!(!flow.take());
    assert!(
        !flow
            .update(&Notice::Credit {
                token: 4,
                available: true
            })
            .unwrap()
    );
    assert!(flow.update(&state(2)).unwrap());
    assert!(!flow.take());
    flow.update(&grant).unwrap();
    flow.update(&grant).unwrap();
    assert!(flow.take());
    assert!(!flow.take());
    flow.update(&grant).unwrap();
    flow.update(&state(3)).unwrap();
    assert!(!flow.take());
    flow.update(&state(2)).unwrap();
    assert!(flow.available());
    assert_eq!(flow.update(&state(8)), Err(Error::Field));
    assert_eq!(flow.state(), State::Active);
    let revoked = Notice::parse(event(2, 4, &[3, 0, 0, 0, 0])).unwrap();
    flow.update(&revoked).unwrap();
    assert!(!flow.take());
    flow.update(&state(1)).unwrap();
    assert_eq!(flow.update(&state(2)), Err(Error::Mismatch));
    flow.update(&grant).unwrap();
    assert!(!flow.take());
}

#[test]
fn tag_rounds_and_rejected_rounds() {
    let c = Command::Schedule(0x0b01, Schedule::Rounds(&[4, 7, 16]));
    let mut out = [0; 12];
    assert_eq!(c.encode(&mut out), Ok(12));
    assert_eq!(out, [0x21, 9, 0, 8, 1, 11, 0, 0, 3, 4, 7, 16]);
    let reply = |payload| {
        Response::parse(
            Message {
                id: c.id().response(),
                payload,
            },
            c.id(),
        )
        .unwrap()
    };
    assert_eq!(
        reply(&[0, 3, 4, 7, 16]).success(),
        Ok(Reply::Rounds(&[4, 7, 16]))
    );
    let failed = reply(&[9, 1, 7]);
    assert_eq!(failed.success(), Err(Error::Status(9)));
    assert_eq!(failed.rounds(), Ok(&[7][..]));
    assert_eq!(reply(&[0, 2, 4]).success(), Err(Error::Length));
    assert_eq!(
        Command::Schedule(0, Schedule::Rounds(&[0; 256])).payload_len(),
        Err(Error::Length)
    );
}

fn expect(command: Command<'_>, id: u8, payload: &[u8]) {
    let mut out = [0; 48];
    let m = command.message(&mut out).unwrap();
    assert_eq!(m.id, Id::command(1, id));
    assert_eq!(m.payload, payload);
    assert_eq!(
        Response::parse(
            Message {
                id: m.id.response(),
                payload: &[0]
            },
            m.id
        )
        .unwrap()
        .success(),
        Ok(Reply::Ack)
    );
}
#[test]
fn hybrid_and_allocation() {
    let p = Phase {
        token: 6,
        start: 3,
        end: 259,
        control: 2,
        address: Short(0x4212),
    };
    expect(
        Command::Schedule(
            9,
            Schedule::Controller(&[
                p,
                Phase {
                    address: Extended(0x0102_0304_0506_0708),
                    ..p
                },
            ]),
        ),
        12,
        &[
            9, 0, 0, 0, 2, 6, 0, 0, 0, 3, 0, 3, 1, 2, 18, 66, 6, 0, 0, 0, 3, 0, 3, 1, 2, 8, 7, 6,
            5, 4, 3, 2, 1,
        ],
    );
    expect(
        Command::Schedule(9, Schedule::Controlee(&[6, 0x0a12])),
        13,
        &[9, 0, 0, 0, 2, 6, 0, 0, 0, 18, 10, 0, 0],
    );
    assert_eq!(
        Command::Schedule(9, Schedule::Controller(&[Phase { end: 0, ..p }])).payload_len(),
        Err(Error::Field)
    );
    let peers = [
        Allocation {
            address: Short(1),
            slots: &[1, 0],
            stop: false,
        },
        Allocation {
            address: Short(23),
            slots: &[3, 128],
            stop: true,
        },
    ];
    let config = |control| {
        Command::Schedule(
            9,
            Schedule::Data {
                repetition: 7,
                control,
                peers: &peers,
            },
        )
    };
    expect(
        config(2),
        14,
        &[9, 0, 0, 0, 7, 2, 2, 1, 0, 1, 0, 0, 23, 0, 3, 128, 1],
    );
    for invalid in [0, 1, 3, 14] {
        let mut guard = [45; 48];
        assert_eq!(config(invalid).encode(&mut guard), Err(Error::Length));
        assert_eq!(guard, [45; 48]);
    }
    assert_eq!(
        Notice::parse(event(1, 14, &[9, 0, 0, 0, 4])),
        Ok(Notice::Allocation {
            token: 9,
            status: 4
        })
    );
    assert!(Notice::parse(event(1, 14, &[9, 0, 0, 0, 4, 2])).is_err());
}

#[test]
fn large_phase_requires_control_fragmentation() {
    let a = Allocation {
        address: Extended(23),
        slots: &[6; 128],
        stop: false,
    };
    let peers = [a, a];
    let c = Command::Schedule(
        93,
        Schedule::Data {
            repetition: 4,
            control: 15,
            peers: &peers,
        },
    );
    let mut buf = [0; 300];
    assert_eq!(c.encode(&mut buf), Err(Error::Length));
    let mut pieces = c.message(&mut buf).unwrap().fragments(255).unwrap();
    assert_eq!(pieces.len(), 2);
    let f = pieces.next().unwrap();
    assert_eq!(f.payload.len(), 255);
    assert!(f.more);
    assert_eq!(
        pieces.next().unwrap().payload,
        &[&[6; 25][..], &[0]].concat()
    );
}

#[test]
fn multicast_versions_need_external_selector() {
    let m = event(
        1,
        7,
        &[
            1, 2, 3, 4, 5, 2, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14,
        ],
    );
    // Length, session token and status granularity are all plausible for both.
    let mut v1 = Multicast::parse(Version::V1, m).unwrap();
    assert_eq!(v1.token(), 0x0403_0201);
    assert_eq!(v1.remaining(), Some(5));
    assert_eq!(v1.len(), 2);
    assert_eq!(
        v1.next(),
        Some(Status {
            address: 513,
            subsession: Some(0x0605_0403),
            status: 7
        })
    );
    assert_eq!(
        v1.next(),
        Some(Status {
            address: 0x0908,
            subsession: Some(0x0d0c_0b0a),
            status: 14
        })
    );
    assert_eq!(v1.len(), 0);
    let mut v2 = Multicast::parse(Version::V2, m).unwrap();
    assert_eq!(v2.remaining(), None);
    assert_eq!(v2.len(), 5);
    assert_eq!(
        v2.next(),
        Some(Status {
            address: 258,
            subsession: None,
            status: 2
        })
    );
    for n in 0..m.payload.len() {
        let short = Message {
            payload: &m.payload[..n],
            ..m
        };
        assert!(Multicast::parse(Version::V1, short).is_err());
        assert!(Multicast::parse(Version::V2, short).is_err());
    }
    let req = Id::command(1, 7);
    assert_eq!(
        Response::parse(
            Message {
                id: req.response(),
                payload: &[0, 1, 10, 20, 3]
            },
            req
        )
        .unwrap()
        .success(),
        Ok(Reply::Multicast(&[[10, 20, 3]]))
    );
}

fn private_members<const N: usize>(action: u8) {
    let peer = Peer {
        address: 0x3412,
        subsession: 0x0809,
    };
    let material = [251; N];
    let entry = Member {
        peer,
        material: &material,
    };
    let mut output = [0; 44];
    let msg = members(7, &[entry], &mut output).unwrap();
    assert_eq!(msg.id, Id::command(1, 7));
    assert_eq!(
        &msg.payload[..12],
        &[7, 0, 0, 0, action, 1, 18, 52, 9, 8, 0, 0]
    );
    assert_eq!(&msg.payload[12..], &material);
    let mut raw = [0; 48];
    let n = msg.encode(&mut raw).unwrap();
    let mut fragments = msg.fragments(16).unwrap();
    let frame = fragments.next().unwrap();
    let frames = Frames::new(&raw[..n]).unwrap();
    let tlv = Tlv {
        id: 22,
        value: &material,
    };
    let data = Data {
        token: 1,
        peer: 35,
        sequence: 5,
        bytes: &material,
    };
    let log = format!("{msg:?} {frame:?} {fragments:?} {frames:?} {tlv:?} {data:?}");
    assert!(!log.contains("251"));
    assert_eq!(Frame::parse(&raw[..n]).unwrap().payload, msg.payload);
    output.fill(0);
    raw.fill(0);
}
#[test]
fn private_subsessions() {
    private_members::<16>(2);
    private_members::<32>(3);
    let mut out = [15; 9];
    assert_eq!(members::<8>(2, &[], &mut out), Err(Error::Field));
    assert_eq!(members::<32>(2, &[], &mut out[..4]), Err(Error::Short));
    assert_eq!(out, [15; 9]);
}

proptest! {
 #[test]
 fn sent_data(token in any::<u32>(),peer in any::<u64>(),sequence in any::<u16>(),payload in prop::collection::vec(any::<u8>(),0..513)){
 let data=Data{token,peer,sequence,bytes:&payload};
 let mut out=[0;529];
 let msg=data.send(&mut out).unwrap();
 prop_assert_eq!(Data::sent(msg),Ok(data));
 prop_assert_eq!(Data::receive(msg),Err(Error::Mismatch));
 prop_assert_eq!(Data::sent(Message{payload:&msg.payload[..msg.payload.len()-1],..msg}),Err(Error::Short));
 }
}
