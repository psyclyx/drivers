//! UCI DATA credits, application ACKs, unrelated packets and cancellation.
mod common;
use common::*;
use hw::time::ms;
use qm35::{
    Error, Fault, Invalid, State, Wait,
    client::{Client, DataOptions, Incoming, Phase, Status},
};
use qm35_model::{Model, ModelConfig};
use uci::{
    Command, Message, Notice, Reply,
    command::Scope,
    data::Data,
    ranging::Address,
    session::{Allocation, Flow, Schedule, State as Session},
};

fn ask<'a>(
    s: &World,
    c: &mut Radio,
    l: &mut Model,
    host: &'a mut Client<'_>,
    command: Command<'_>,
) -> Reply<'a> {
    let mut body = [0; 128];
    let msg = command.message(&mut body).unwrap();
    s.run(host.call(c, l, s, msg, &mut |_| {}))
        .unwrap()
        .success()
        .unwrap()
}

fn activate(
    s: &World,
    controller: &mut Radio,
    link: &mut Model,
    host: &mut Client<'_>,
) -> (Flow, u16) {
    let mut body = [0; 128];
    let Reply::Device(info) = ask(s, controller, link, host, Command::DeviceInfo) else {
        panic!()
    };
    let version = info.version();
    let Reply::Values(caps) = ask(s, controller, link, host, Command::Capabilities) else {
        panic!()
    };
    let limit = version.data_limit(caps).unwrap();
    let Reply::Session(handle) = ask(
        s,
        controller,
        link,
        host,
        Command::Init {
            id: 7,
            session_type: 1,
        },
    ) else {
        panic!()
    };
    let token = handle.unwrap_or(7);
    let mut flow = Flow::new(token);
    let mut assignment = false;
    let mut observe = |event: Incoming<'_>| {
        let Incoming::Packet(f) = event else { panic!() };
        let n = Notice::parse(Message {
            id: f.id,
            payload: f.payload,
        })
        .unwrap();
        assignment |= matches!(n,Notice::Allocation{token:t,status:0} if t==token);
        flow.update(&n).unwrap();
    };
    let list = [Allocation {
        address: Address::Short(8),
        slots: &[1, 2],
        stop: false,
    }];
    for command in [
        Command::Set(Scope::Session(token), &[]),
        Command::Schedule(
            token,
            Schedule::Data {
                repetition: 2,
                control: 2,
                peers: &list,
            },
        ),
        Command::Start(token),
    ] {
        let m = command.message(&mut body).unwrap();
        s.run(host.call(controller, link, s, m, &mut observe))
            .unwrap()
            .success()
            .unwrap();
    }
    assert!(s.run(host.pump(controller, link, s, &mut observe)).unwrap());
    assert!(!s.run(host.pump(controller, link, s, &mut observe)).unwrap());
    assert!(assignment);
    assert!(flow.available());
    (flow, limit)
}

fn data<'a>(token: u32, sequence: u16, bytes: &[u8], body: &'a mut [u8]) -> Message<'a> {
    Data {
        token,
        peer: 8,
        sequence,
        bytes,
    }
    .send(body)
    .unwrap()
}

#[test]
fn per_fragment_and_next_message_credit() {
    for (handles, packet) in [(true, 275), (false, 36)] {
        let (s, mut l, mut c) = up_with(ModelConfig {
            handles,
            packet,
            ..ModelConfig::default()
        });
        let mut tx = [0; 512];
        let mut rx = [0; 64];
        let mut reply = [0; 32];
        let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
        let (mut flow, limit) = activate(&s, &mut c, &mut l, &mut host);
        assert_eq!(limit, packet);
        assert_eq!(flow.token() == 7, !handles);
        let mut payload = [0; 490];
        let mut body = [0; 510];
        for seq in 0..2 {
            payload[0] = seq as u8;
            let m = data(flow.token(), seq, &payload, &mut body);
            let first = l.writes.len();
            let mut sender = host
                .sender(
                    &mut flow,
                    m,
                    DataOptions {
                        packet: limit,
                        ..DataOptions::AOSP
                    },
                )
                .unwrap();
            let status = s
                .run(sender.finish(&mut c, &mut l, &s, &mut |_| {}))
                .unwrap();
            assert!(status.success());
            assert_eq!(status.count, 1);
            assert_eq!(sender.submitted(), m.payload.len());
            assert!(!sender.flow().available());
            assert_eq!(
                s.run(sender.step(&mut c, &mut l, &s, &mut |_| panic!())),
                Ok(Some(status))
            );
            assert_eq!(host.phase(), Phase::Idle);
            assert_eq!(l.queued(), 1);
            let written = &l.writes[first..];
            let chunks = m.payload.chunks(usize::from(packet));
            assert_eq!(written.len(), chunks.len());
            for (i, ((layer, wire), chunk)) in written.iter().zip(chunks).enumerate() {
                assert_eq!(*layer, 2);
                let [lo, hi] = (chunk.len() as u16).to_le_bytes();
                let tag = if i + 1 == written.len() { 1 } else { 17 };
                assert_eq!(&wire[..4], &[tag, 0, lo, hi]);
                assert_eq!(&wire[4..], chunk);
            }
        }
        assert_eq!(l.errors, 0);
    }
}

fn script() -> (World, Model, Radio) {
    up_with(ModelConfig {
        respond: false,
        ..ModelConfig::default()
    })
}
fn active() -> Flow {
    let mut flow = Flow::new(9);
    flow.update(&Notice::Session {
        token: 9,
        state: 2,
        reason: 0,
    })
    .unwrap();
    flow
}
const CREDIT: &[u8] = &[0x62, 4, 0, 5, 9, 0, 0, 0, 1];
const OK: &[u8] = &[0x62, 5, 0, 8, 9, 0, 0, 0, 74, 1, 1, 3];
const AGAIN: &[u8] = &[0x60, 7, 0, 1, 10];

#[test]
fn timeout_partial_credit_and_unrelated_status() {
    let (s, mut l, mut c) = script();
    let mut tx = [0; 20];
    let mut rx = [0; 128];
    let mut reply = [0; 8];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let mut body = [0; 32];
    let m = data(9, 330, &[9; 11], &mut body);
    let mut flow = active();
    assert_eq!(
        s.run(host.begin(&mut c, &mut l, &s, m)),
        Err(Invalid::Length.into())
    );
    let mut sender = host.sender(&mut flow, m, DataOptions::AOSP).unwrap();
    assert_eq!(
        s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
        Ok(None)
    );
    assert_eq!(sender.submitted(), 16);
    l.deliver(4, &[8, 4, 3]);
    l.deliver(
        2,
        &[
            0x62, 4, 0, 5, 9, 0, 0, 0, 0, 0x62, 4, 0, 5, 3, 0, 0, 0, 1, 0x72, 4, 0, 3, 9, 0, 0,
        ],
    );
    let mut seen = Vec::new();
    let mut observe = |event: Incoming<'_>| {
        seen.push(match event {
            Incoming::Packet(packet) => packet.id.opcode,
            Incoming::Other(_) => 255,
        });
    };
    let result = s
        .run_within(ms(4), sender.finish(&mut c, &mut l, &s, &mut observe))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Transfer,
            ..
        })
    ));
    assert!(!sender.flow().available());
    assert_eq!(l.writes.len(), 1);
    l.deliver(2, &[0x62, 4, 0, 2, 0, 1]);
    assert_eq!(
        s.run(sender.step(&mut c, &mut l, &s, &mut observe)),
        Ok(None)
    );
    assert!(sender.flow().available());
    assert_eq!(
        s.run(sender.step(&mut c, &mut l, &s, &mut observe)),
        Ok(None)
    );
    assert_eq!(sender.submitted(), 27);
    assert_eq!(l.writes.len(), 2);
    let mut stale = OK.to_vec();
    stale[9] = 0;
    let mut other = OK.to_vec();
    other[4] = 4;
    l.deliver(
        2,
        &[&stale[..], &other[..], CREDIT, &[0x72, 5, 0, 1, 9]].concat(),
    );
    l.deliver(2, &[0x62, 5, 0, 7, 0, 0, 0, 74, 1, 2, 1]);
    let status = s
        .run(sender.finish(&mut c, &mut l, &s, &mut observe))
        .unwrap();
    assert_eq!(
        status,
        Status {
            status: 2,
            count: 1
        }
    );
    assert!(!status.success());
    assert!(flow.available());
    assert_eq!(seen, [255, 4, 4, 4, 4, 5, 5, 4, 5, 5]);
    assert_eq!(l.writes.len(), 2);
}

#[test]
fn explicit_packet_retry_reuses_only_latest_fragment() {
    let (s, mut l, mut c) = script();
    let mut tx = [0; 20];
    let mut rx = [0; 128];
    let mut reply = [0; 8];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let mut body = [0; 32];
    let m = data(9, 330, &[58; 5], &mut body);
    let mut flow = active();
    let mut sender = host
        .sender(
            &mut flow,
            m,
            DataOptions {
                retries: 1,
                ..DataOptions::AOSP
            },
        )
        .unwrap();
    for i in 0..2 {
        assert_eq!(
            s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
            Ok(None)
        );
        l.deliver(2, AGAIN);
        for _ in 0..2 {
            assert_eq!(
                s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
                Ok(None)
            );
        }
        assert_eq!(l.writes.len(), 2 + 2 * i);
        assert_eq!(l.writes[2 * i], l.writes[2 * i + 1]);
        assert!(!sender.flow().available());
        if i == 0 {
            l.deliver(2, CREDIT);
            s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})).unwrap();
        }
    }
    assert_ne!(l.writes[0], l.writes[2]);
    l.deliver(2, OK);
    assert_eq!(
        s.run(sender.finish(&mut c, &mut l, &s, &mut |_| {})),
        Ok(Status {
            status: 1,
            count: 3
        })
    );
}

#[test]
fn interruption_malformed_status_and_stop_poison_sender() {
    for (block, error) in [
        (&[0x60, 1, 0, 1, 255][..], Fault::Radio(255).into()),
        (AGAIN, Fault::Uci(uci::Error::Status(10)).into()),
        (OK, Fault::Uci(uci::Error::Mismatch).into()),
        (
            &[0x62, 4, 0, 5, 9, 0, 0, 0, 2],
            Fault::Uci(uci::Error::Field).into(),
        ),
        (
            &[0x61, 2, 0, 6, 9, 0, 0, 0, 3, 1],
            Fault::Inactive(Session::Idle).into(),
        ),
    ] {
        let (s, mut l, mut c) = script();
        let mut tx = [0; 20];
        let mut rx = [0; 128];
        let mut reply = [0; 8];
        let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
        let mut body = [0; 32];
        let m = data(9, 330, &[9], &mut body);
        let mut flow = active();
        let mut sender = host
            .sender(
                &mut flow,
                m,
                DataOptions {
                    retries: 0,
                    ..DataOptions::AOSP
                },
            )
            .unwrap();
        s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})).unwrap();
        l.deliver(2, block);
        assert_eq!(
            s.run(sender.finish(&mut c, &mut l, &s, &mut |_| {})),
            Err(error)
        );
        assert_eq!(
            s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
            Err(Invalid::State.into())
        );
        assert_eq!(host.phase(), Phase::Failed(m.id));
        assert_eq!(l.writes.len(), 1);
        s.run(c.reset(&mut l, &s)).unwrap();
        host.after_reset();
        assert_eq!(host.phase(), Phase::Idle);
    }
}

#[test]
fn tx_cancellation_cannot_regain_credit() {
    let (s, mut l, mut c) = up_with(ModelConfig {
        respond: false,
        latency: ms(5),
        ..ModelConfig::default()
    });
    let mut tx = [0; 32];
    let mut rx = [0; 128];
    let mut reply = [0; 8];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let mut body = [0; 32];
    let m = data(9, 330, &[9], &mut body);
    let mut flow = active();
    let mut sender = host.sender(&mut flow, m, DataOptions::AOSP).unwrap();
    assert_eq!(
        s.run_within(ms(1), sender.step(&mut c, &mut l, &s, &mut |_| {})),
        None
    );
    assert_eq!(c.state(), State::Busy);
    assert_eq!(l.writes.len(), 1);
    assert_eq!(
        s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
        Err(Invalid::State.into())
    );
    assert_eq!(host.phase(), Phase::Failed(m.id));
    assert!(!flow.available());
}

#[test]
fn preflight_and_drop_leave_no_second_writer() {
    let (s, mut l, mut c) = script();
    let mut tx = [0; 32];
    let mut rx = [0; 128];
    let mut reply = [0; 8];
    let mut host = Client::new(&mut tx, &mut rx, &mut reply).unwrap();
    let mut body = [0; 32];
    let m = data(9, 330, &[9], &mut body);
    let mut flow = Flow::new(9);
    assert!(matches!(
        host.sender(&mut flow, m, DataOptions::AOSP),
        Err(Error::Invalid(Invalid::State))
    ));
    flow = active();
    assert!(
        host.sender(
            &mut flow,
            m,
            DataOptions {
                packet: 2,
                ..DataOptions::AOSP
            }
        )
        .is_err()
    );
    assert!(
        host.sender(
            &mut flow,
            Command::Count.message(&mut []).unwrap(),
            DataOptions::AOSP
        )
        .is_err()
    );
    assert_eq!(host.phase(), Phase::Idle);
    assert!(flow.take());
    {
        let mut sender = host.sender(&mut flow, m, DataOptions::AOSP).unwrap();
        assert_eq!(
            s.run(sender.step(&mut c, &mut l, &s, &mut |_| {})),
            Ok(None)
        );
    }
    assert_eq!(host.phase(), Phase::Sending(m.id));
    assert!(host.sender(&mut flow, m, DataOptions::AOSP).is_err());
    assert_eq!(
        s.run(host.pump(&mut c, &mut l, &s, &mut |_| {})),
        Err(Invalid::Pending.into())
    );
    assert_eq!(l.writes.len(), 0);
}
