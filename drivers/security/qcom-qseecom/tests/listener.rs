//! Listener registration, handoff, blocking and object invocation coexistence.
mod common;
#[path = "listener/power.rs"]
mod power;
use common::{CONFIG, L, PROFILE, ready};
use qcom_qseecom::{
    Application, Controller, Error, Event, Fault, Invalid, ListenerMode, Server, State,
};
use qcom_qseecom_model::{Model, Step};
use qtee::app::Listener;
use scm::Reply;
use sim::{DMA_BASE, FlatRegs, Sim};
const BLOCKED: Listener = Listener { blocked: true, ..L };
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
#[test]
fn listeners_use_disjoint_registered_buffers_and_grant_tables() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64), Server::new(12, 128)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut servers);
    assert_eq!(c.listener_mode(), Some(ListenerMode::Session));
    let slot = c.server(L.id).unwrap();
    assert_eq!(
        (slot.registered(), slot.id(), slot.capacity()),
        (true, 11, 64)
    );
    assert_eq!(c.capacity(), 192);
    assert!(s.run(c.register(&mut f, &s, 10)).is_err());
    assert!(s.run(c.register(&mut f, &s, L.id)).is_err());
    assert!(s.run(c.deregister(&mut f, &s, 12)).is_err());
    assert_eq!(
        s.run(c.register(&mut f, &s, 12)),
        Ok(Event::Registered {
            id: 12,
            active: true
        })
    );
    let second = Listener { id: 12, ..L };
    f.firmware.script.extend([
        Step::Listener(BLOCKED, vec![]),
        Step::Listener(L, b"get".to_vec()),
        Step::Listener(second, b"next".to_vec()),
        Step::Output(b"world".to_vec()),
    ]);
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"hi")),
        Ok(Event::Blocked(BLOCKED))
    );
    assert!(s.run(c.send(&mut f, &s, h, 7, b"no")).is_err());
    assert!(s.run(c.answer(&mut f, &s, None)).is_err());
    assert!(s.run(c.deregister(&mut f, &s, 11)).is_err());
    assert!(c.listener(&mut [0; 64]).is_err());
    assert_eq!(s.run(c.resume(&mut f, &s)), Ok(Event::Listener(L)));
    assert_eq!(f.calls.last().unwrap().command.id(), 0x3200_0207);
    assert_eq!(f.calls.last().unwrap().words()[0], u64::from(L.context));
    assert_eq!(c.event(), Some(Event::Listener(L)));
    assert!(c.listener(&mut [0; 63]).is_err());
    let mut data = [0; 128];
    assert_eq!(c.listener(&mut data), Ok(64));
    assert_eq!(&data[..3], b"get");
    assert!(s.run(c.answer(&mut f, &s, Some(&[1; 65]))).is_err());
    assert_eq!(
        s.run(c.answer(&mut f, &s, Some(b"yes"))),
        Ok(Event::Listener(second))
    );
    assert_eq!(c.listener(&mut data), Ok(128));
    assert_eq!(&data[..4], b"next");
    assert!(data[4..].iter().all(|&v| v == 0));
    assert_eq!(
        s.run(c.answer(&mut f, &s, Some(b"done"))),
        Ok(Event::Response(5))
    );
    let mut result = [0; 5];
    assert_eq!(c.response(&mut result), Ok(5));
    assert_eq!(result, *b"world");
    let first = &f.firmware.answers[0];
    let last = &f.firmware.answers[1];
    assert_ne!(first.table, f.firmware.commands[0].table);
    assert_eq!(first.table, last.table);
    let bytes = first.bytes.as_ref().unwrap();
    assert_eq!(&bytes[..3], b"yes");
    assert!(bytes[3..].iter().all(|&v| v == 0));
    assert_eq!(&last.bytes.as_ref().unwrap()[..4], b"done");
    assert_eq!(s.run(c.close(&mut f, &s, h)), Ok(Event::Closed));
    assert!(c.stop(&s).is_err());
    for id in [12, 11] {
        assert_eq!(
            s.run(c.deregister(&mut f, &s, id)),
            Ok(Event::Registered { id, active: false })
        );
        assert!(!f.firmware.registered(id));
    }
    c.stop(&s).unwrap();
}
#[test]
fn legacy_resume_uses_live_application_id() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64)];
    let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut servers, CONFIG).unwrap();
    let mut f = Model::new(&s);
    f.firmware.features.allowlist = 0;
    f.firmware.sessions = false;
    f.firmware.apps.insert(PROFILE.name.to_vec(), 55);
    s.run(c.start(&mut f, &s)).unwrap();
    assert_eq!(c.listener_mode(), Some(ListenerMode::Application));
    s.run(c.register(&mut f, &s, L.id)).unwrap();
    assert_eq!(f.calls.last().unwrap().command.id(), 0x3200_0201);
    let Event::Opened(app) = s.run(c.open(&mut f, &s, PROFILE.name)).unwrap() else {
        panic!()
    };
    f.firmware
        .script
        .extend([Step::Listener(BLOCKED, vec![]), Step::Listener(L, vec![4])]);
    assert_eq!(
        s.run(c.send(&mut f, &s, app, 7, b"ok")),
        Ok(Event::Blocked(BLOCKED))
    );
    assert_eq!(s.run(c.resume(&mut f, &s)), Ok(Event::Listener(L)));
    assert_eq!(f.calls.last().unwrap().command.id(), 0x3200_0204);
    assert_eq!(f.calls.last().unwrap().words()[0], 55);
    assert_eq!(s.run(c.answer(&mut f, &s, None)), Ok(Event::Response(5)));
    assert_eq!(f.calls.last().unwrap().command.id(), 0x3200_0203);
    assert_eq!(f.calls.last().unwrap().words()[1], 0xffff_ffff);
    assert_eq!(f.firmware.answers[0].table, None);
}
#[test]
fn unauthorized_listener_can_only_be_declined() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.firmware.script.extend([
        Step::Listener(L, vec![]),
        Step::Return(Reply([0xffff_ffff, 0, 0])),
    ]);
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"hi")),
        Ok(Event::Listener(L))
    );
    assert_eq!(
        c.listener(&mut [0; 64]),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(
        s.run(c.answer(&mut f, &s, Some(b"x"))),
        Err(Error::Invalid(Invalid::Policy))
    );
    assert_eq!(f.firmware.answers.len(), 0);
    assert!(matches!(
        s.run(c.answer(&mut f, &s, None)),
        Ok(Event::Rejected { .. })
    ));
    assert_eq!(f.firmware.answers[0].table, None);
    assert_eq!(f.firmware.answers[0].bytes, None);
    assert!(!f.firmware.waiting());
}
#[test]
fn injected_object_handoff_returns_terminal_registers() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64)];
    let (mut c, mut f, _) = ready(&s, &mut apps, &mut servers);
    f.with_bus(|m, bus| m.from_object(bus, BLOCKED, &[]));
    assert_eq!(c.from_object(&s, BLOCKED), Ok(Event::Blocked(BLOCKED)));
    assert!(c.from_object(&s, L).is_err());
    f.firmware
        .script
        .extend([Step::Listener(L, vec![73]), Step::Return(Reply([3, 0, 0]))]);
    assert_eq!(s.run(c.resume(&mut f, &s)), Ok(Event::Listener(L)));
    let mut bytes = [0; 64];
    c.listener(&mut bytes).unwrap();
    assert_eq!(bytes[0], 73);
    assert_eq!(
        s.run(c.answer(&mut f, &s, Some(&[]))),
        Ok(Event::Object(Reply([3, 0, 0])))
    );
    assert_eq!(c.state(), State::Running);
}
#[test]
fn invalid_blocked_target_cannot_be_acknowledged() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.firmware.script.push_back(Step::Listener(BLOCKED, vec![]));
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"ok")),
        Err(Error::Device(Fault::Listener))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(s.run(c.resume(&mut f, &s)).is_err());
    c.after_reset(&s);
    assert!(c.application(h).is_err());
}
#[test]
fn handoff_budget_includes_every_unblock() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(L.id, 64)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut servers);
    for _ in 0..=CONFIG.rounds {
        f.firmware.script.push_back(Step::Listener(BLOCKED, vec![]));
    }
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"ok")),
        Ok(Event::Blocked(BLOCKED))
    );
    for _ in 1..CONFIG.rounds {
        assert_eq!(s.run(c.resume(&mut f, &s)), Ok(Event::Blocked(BLOCKED)));
    }
    assert_eq!(
        s.run(c.resume(&mut f, &s)),
        Err(Error::Device(Fault::Rounds))
    );
    assert_eq!(c.state(), State::Failed);
    assert!(f.firmware.waiting());
}
