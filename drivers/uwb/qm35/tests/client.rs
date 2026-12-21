//! Complete UCI exchanges through the modeled SPI target.
mod common;
use common::*;
use hw::time::ms;
use qm35::{
    Error, Fault, Invalid, Layer, Wait,
    client::{Client, Incoming, Phase},
    diagnostic::Event,
};
use qm35_model::{Fault as Inject, ModelConfig};
use uci::{Command, Kind, Message, Notice, Reply, Tlv, command::Scope, data::Data};

#[test]
fn ranging_session_lifecycle_both_uci_versions() {
    for handles in [false, true] {
        let (s, mut l, mut c) = up_with(ModelConfig {
            handles,
            fragment: 3,
            ..ModelConfig::default()
        });
        let mut tx = [0; 8];
        let mut rx = [0; 64];
        let mut rsp = [0; 64];
        let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
        let mut states = Vec::new();
        let mut handle = |event: Incoming<'_>| {
            if let Incoming::Packet(part) = event {
                let msg = Message {
                    id: part.id,
                    payload: part.payload,
                };
                if let Notice::Session { state, .. } = Notice::parse(msg).unwrap() {
                    states.push(state);
                }
            }
        };
        let mut cmd = [0; 64];
        let init = Command::Init {
            id: 77,
            session_type: 0,
        }
        .message(&mut cmd)
        .unwrap();
        let Reply::Session(token) = s
            .run(host.call(&mut c, &mut l, &s, init, &mut handle))
            .unwrap()
            .success()
            .unwrap()
        else {
            panic!()
        };
        assert_eq!(token.is_some(), handles);
        let key = token.unwrap_or(77);
        let params = [
            Tlv { id: 4, value: &[8] },
            Tlv {
                id: 6,
                value: &[2, 1],
            },
        ];
        for (command, state) in [
            (Command::Set(Scope::Session(key), &params), Some(3)),
            (Command::Start(key), Some(2)),
            (Command::Stop(key), Some(3)),
            (Command::Deinit(key), None),
            (Command::Count, None),
        ] {
            let msg = command.message(&mut cmd).unwrap();
            let reply = s
                .run(host.call(&mut c, &mut l, &s, msg, &mut handle))
                .unwrap()
                .success()
                .unwrap();
            assert!(matches!(
                reply,
                Reply::Ack | Reply::Settings(_) | Reply::Count(0)
            ));
            assert_eq!(l.session(key), state);
        }
        assert_eq!(states, [0, 3, 2, 3, 1]);
        assert_eq!(l.errors, 0);
        assert_eq!(l.queued(), 0);
        assert!(l.messages.iter().any(|m| m[0] == 0xc0));
    }
}
#[test]
fn packet_aggregation_preserves_order_and_response() {
    let (s, mut l, mut c) = up_with(ModelConfig {
        respond: false,
        ..ModelConfig::default()
    });
    let mut tx = [0; 8];
    let mut rx = [0; 64];
    let mut rsp = [0; 64];
    let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
    l.deliver(4, &[0, 0, 1, 0, 42]);
    l.deliver(
        2,
        &[
            0x60, 1, 0, 1, 1, 0x42, 3, 0, 1, 8, 0x51, 5, 0, 1, 0, 0x61, 2, 0, 6, 7, 0, 0, 0, 2, 3,
            0x41, 5, 0, 1, 4, 0x60, 1, 0, 1, 2,
        ],
    );
    let mut seen = Vec::new();
    let cmd = Command::Count.message(&mut []).unwrap();
    let response = s
        .run(host.call(&mut c, &mut l, &s, cmd, &mut |event| {
            seen.push(match event {
                Incoming::Packet(f) => f.payload[0],
                Incoming::Other(b) => b.bytes[4],
            });
        }))
        .unwrap();
    assert_eq!(response.success(), Ok(Reply::Count(4)));
    assert_eq!(seen, [42, 1, 8, 7, 2]);
    assert_eq!(host.phase(), Phase::Idle);
}
#[test]
fn timeout_then_resume_no_replay() {
    let (s, mut l, mut c) = up();
    let mut tx = [0; 8];
    let mut rx = [0; 64];
    let mut rsp = [0; 64];
    let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
    l.inject(Inject::Silent);
    let msg = Command::DeviceInfo.message(&mut []).unwrap();
    let r = s
        .run_within(ms(4), host.call(&mut c, &mut l, &s, msg, &mut |_| {}))
        .unwrap();
    assert!(matches!(
        r,
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(host.phase(), Phase::Waiting(msg.id));
    assert_eq!(
        s.run(host.begin(&mut c, &mut l, &s, msg)),
        Err(Invalid::Pending.into())
    );
    l.deliver(2, &[0x40, 2, 0, 1, 10]);
    let status = s.run(host.finish(&mut c, &mut l, &s, &mut |_| {})).unwrap();
    assert_eq!(status.status, 10);
    assert_eq!(l.writes.len(), 1);
    assert_eq!(host.phase(), Phase::Idle);
}
#[test]
fn malformed_and_large_responses_require_resynchronization() {
    for (bytes, expected) in [
        (
            &[0x40, 2, 0, 3, 0, 1][..],
            Fault::Uci(uci::Error::Short).into(),
        ),
        (&[0x40, 2, 0, 3, 0, 1, 2][..], Invalid::Buffer.into()),
    ] {
        let (s, mut l, mut c) = up_with(ModelConfig {
            respond: false,
            ..ModelConfig::default()
        });
        let mut tx = [0; 8];
        let mut rx = [0; 32];
        let mut rsp = [0; 2];
        let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
        l.deliver(2, bytes);
        let msg = Command::DeviceInfo.message(&mut []).unwrap();
        let r = s.run(host.call(&mut c, &mut l, &s, msg, &mut |_| {}));
        assert_eq!(r, Err(expected));
        assert_eq!(host.phase(), Phase::Failed(msg.id));
        s.run(c.reset(&mut l, &s)).unwrap();
        host.after_reset();
        assert_eq!(host.phase(), Phase::Idle);
    }
}
#[test]
fn data_packets_and_completion() {
    let (s, mut l, mut c) = up_with(ModelConfig {
        handles: false,
        ..ModelConfig::default()
    });
    let mut tx = [0; 278];
    let mut rx = [0; 64];
    let mut rsp = [0; 8];
    let mut host = Client::new(&mut tx, &mut rx, &mut rsp).unwrap();
    let mut buf = [0; 400];
    for command in [
        Command::Init {
            id: 9,
            session_type: 1,
        },
        Command::Start(9),
    ] {
        let m = command.message(&mut buf).unwrap();
        s.run(host.call(&mut c, &mut l, &s, m, &mut |_| {}))
            .unwrap()
            .success()
            .unwrap();
    }
    assert!(s.run(host.pump(&mut c, &mut l, &s, &mut |_| {})).unwrap());
    let msg = Data {
        token: 9,
        peer: 12,
        sequence: 271,
        bytes: &[55; 258],
    }
    .send(&mut buf)
    .unwrap();
    s.run(host.begin(&mut c, &mut l, &s, msg)).unwrap();
    assert_eq!(host.phase(), Phase::Idle);
    let block = s.run(c.poll(&mut l, &s, &mut rx)).unwrap().unwrap();
    assert_eq!(block.layer(), Some(Layer::Uci));
    let Event::Uci(mut packets) = block.decode().unwrap() else {
        panic!()
    };
    let part = packets.next().unwrap();
    assert_eq!(part.id.kind, Kind::Notification);
    assert_eq!(
        Notice::parse(Message {
            id: part.id,
            payload: part.payload
        }),
        Ok(Notice::Transfer {
            token: 9,
            sequence: 271,
            status: 0,
            count: 1
        })
    );
    assert_eq!(l.errors, 0);
}

#[test]
fn explicit_retry_with_and_without_transaction_match() {
    for generic in [false, true] {
        let (s, mut l, mut c) = up();
        let mut tx = [0; 6];
        let mut rx = [0; 64];
        let mut reply = [0; 16];
        let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
        let mut payload = [0; 8];
        let command = Command::Init {
            id: 15,
            session_type: 1,
        }
        .message(&mut payload)
        .unwrap();
        let mut events = 0;
        l.inject(Inject::Retry(generic));
        let ack = s
            .run(host.call_retry(&mut c, &mut l, &s, command, 1, &mut |_| events += 1))
            .unwrap();
        assert!(matches!(ack.success(), Ok(Reply::Session(Some(_)))));
        assert_eq!(events, usize::from(generic));
        assert_eq!(l.writes.len(), 6);
        assert_eq!(&l.writes[..3], &l.writes[3..]);
        assert_eq!(l.errors, 0);
        let count = Command::Count.message(&mut []).unwrap();
        assert_eq!(
            s.run(host.call_retry(&mut c, &mut l, &s, count, 1, &mut |_| {})),
            Err(Invalid::Pending.into())
        );
        assert!(s.run(host.pump(&mut c, &mut l, &s, &mut |_| {})).unwrap());
        l.inject(Inject::Retry(generic));
        let last = s.run(host.call_retry(&mut c, &mut l, &s, count, 0, &mut |_| {}));
        if generic {
            assert_eq!(last, Err(Fault::Uci(uci::Error::Status(10)).into()));
        } else {
            assert_eq!(last.unwrap().status, 10);
        }
        assert_eq!(host.phase(), Phase::Idle);
        assert_eq!(l.writes.len(), 7);
    }
}
#[test]
fn command_timeout_with_retry_budget_never_republishes() {
    let (s, mut l, mut c) = up();
    let mut tx = [0; 6];
    let mut rx = [0; 64];
    let mut reply = [0; 16];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let msg = Command::DeviceInfo.message(&mut []).unwrap();
    l.inject(Inject::Silent);
    let result = s
        .run_within(
            ms(4),
            host.call_retry(&mut c, &mut l, &s, msg, 3, &mut |_| {}),
        )
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Response,
            ..
        })
    ));
    assert_eq!(l.writes.len(), 1);
    l.deliver(2, &[0x40, 2, 0, 1, 9]);
    assert_eq!(
        s.run(host.finish(&mut c, &mut l, &s, &mut |_| {}))
            .unwrap()
            .status,
        9
    );
}
