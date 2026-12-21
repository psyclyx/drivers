//! Transport cancellation and protocol rejection boundaries.
mod common;
use common::{CONFIG, L, PROFILE, ready};
use core::pin::pin;
use hw::{Kind, exec::step, time::ms};
use qcom_qseecom::{Application, Controller, Error, Event, Fault, Invalid, Server, State, Wait};
use qcom_qseecom_model::{Failure, Model, Step};
use qtee::app::Details;
use scm::Reply;
use sim::{DMA_BASE, FlatRegs, Sim};
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
#[test]
fn explicit_busy_can_resume_or_cancel_before_delivery() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.firmware.busy = 3;
    let start = s.now();
    let result = s
        .run_within(ms(50), c.send(&mut f, &s, h, 7, b"hi"))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Busy,
            ..
        })
    ));
    assert_eq!(s.now() - start, ms(20));
    assert_eq!(c.state(), State::Prepared);
    assert_eq!(f.firmware.commands.len(), 0);
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(Event::Response(5)));
    assert_eq!(f.firmware.commands.len(), 1);
    f.failures.extend([Failure::Busy; 3]);
    assert!(
        s.run_within(ms(50), c.close(&mut f, &s, h))
            .unwrap()
            .is_err()
    );
    c.cancel(&s).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(c.application(h).unwrap().references(), 1);
    assert_eq!(s.run(c.close(&mut f, &s, h)), Ok(Event::Closed));
}
#[test]
fn application_busy_and_negative_completion_are_different() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.firmware.busy = 1;
    f.firmware
        .script
        .push_back(Step::Return(Reply([(-19i64).cast_unsigned(), 2, 3])));
    let before = s.now();
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"hi")),
        Ok(Event::Rejected {
            code: -19,
            details: Details { kind: 2, data: 3 }
        })
    );
    assert_eq!(s.now() - before, ms(10));
    assert_eq!(f.firmware.commands.len(), 1);
    assert!(c.response(&mut [0; 5]).is_err());
    assert_eq!(c.state(), State::Running);
}
#[test]
fn uncertain_shutdown_cannot_be_replayed() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.failures.push_back(Failure::Lost(Kind::Timeout));
    assert_eq!(
        s.run(c.close(&mut f, &s, h)),
        Err(Error::Device(Fault::Transport(Kind::Timeout)))
    );
    assert_eq!(c.state(), State::Pending);
    assert!(s.run(c.drive(&mut f, &s)).is_err());
    assert!(c.cancel(&s).is_err());
    assert!(s.run(c.close(&mut f, &s, h)).is_err());
    assert_eq!(f.firmware.shutdowns, [42]);
    assert_eq!(c.resolve(&s, f.last), Ok(Some(Event::Closed)));
    assert!(c.application(h).is_err());
    assert!(c.resolve(&s, f.last).is_err());
    c.stop(&s).unwrap();
}
#[test]
fn dropped_send_needs_positive_evidence_of_non_delivery() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut []);
    f.delay = ms(10);
    {
        let operation = pin!(c.send(&mut f, &s, h, 7, b"ok"));
        assert!(step(operation).is_pending());
    }
    assert_eq!(c.state(), State::Pending);
    assert_eq!(c.resolve(&s, None), Ok(None));
    assert_eq!(s.run(c.drive(&mut f, &s)), Ok(Event::Response(5)));
    assert_eq!(f.firmware.commands.len(), 1);
}
#[test]
fn listener_response_keeps_original_payload_until_confirmed() {
    let s = world();
    let mut apps = [Application::new(PROFILE)];
    let mut servers = [Server::new(11, 64)];
    let (mut c, mut f, h) = ready(&s, &mut apps, &mut servers);
    f.firmware
        .script
        .extend([Step::Listener(L, vec![6]), Step::Output(b"value".to_vec())]);
    assert_eq!(
        s.run(c.send(&mut f, &s, h, 7, b"ok")),
        Ok(Event::Listener(L))
    );
    f.firmware.busy = 3;
    let pending = s.run(c.answer(&mut f, &s, Some(b"original")));
    assert!(matches!(pending, Err(Error::Timeout { .. })));
    assert!(c.cancel(&s).is_err());
    assert!(s.run(c.answer(&mut f, &s, Some(b"new"))).is_err());
    f.failures.push_back(Failure::Lost(Kind::Gone));
    assert_eq!(s.run(c.drive(&mut f, &s)), Err(Error::Gone));
    assert_eq!(f.firmware.answers.len(), 1);
    assert_eq!(
        &f.firmware.answers[0].bytes.as_ref().unwrap()[..8],
        b"original"
    );
    assert_eq!(c.resolve(&s, f.last), Ok(Some(Event::Response(5))));
    let mut bytes = [0; 5];
    c.response(&mut bytes).unwrap();
    assert_eq!(bytes, *b"value");
}
#[test]
fn lost_registration_and_rejected_deregistration_hold_resources() {
    let s = world();
    let mut f = Model::new(&s);
    let mut servers = [Server::new(L.id, 64)];
    let mut c = Controller::new(s.alloc(512, 64), &mut [], &mut servers, CONFIG).unwrap();
    s.run(c.start(&mut f, &s)).unwrap();
    f.failures.push_back(Failure::Lost(Kind::Device));
    assert!(s.run(c.register(&mut f, &s, L.id)).is_err());
    assert!(f.firmware.registered(L.id));
    assert!(c.stop(&s).is_err());
    assert_eq!(
        c.resolve(&s, f.last),
        Ok(Some(Event::Registered {
            id: L.id,
            active: true
        }))
    );
    f.firmware
        .script
        .push_back(Step::Return(Reply([0xffff_ffff, 0, 0])));
    assert!(matches!(
        s.run(c.deregister(&mut f, &s, L.id)),
        Ok(Event::Rejected { .. })
    ));
    assert_eq!(c.stop(&s), Err(Error::Invalid(Invalid::Active)));
    assert!(c.server(L.id).unwrap().registered());
    assert_eq!(
        s.run(c.deregister(&mut f, &s, L.id)),
        Ok(Event::Registered {
            id: L.id,
            active: false
        })
    );
    c.stop(&s).unwrap();
}
#[test]
fn malformed_replies_never_grant_applications() {
    for reply in [
        [0, 0xee02, 1],
        [0, 0xee01, 0],
        [0, 0xee01, 1 << 32],
        [3, 0, 0],
        [4, 1, 0],
    ] {
        let s = world();
        let mut apps = [Application::new(PROFILE)];
        let mut c = Controller::new(s.alloc(512, 64), &mut apps, &mut [], CONFIG).unwrap();
        let mut f = Model::new(&s);
        s.run(c.start(&mut f, &s)).unwrap();
        f.firmware.script.push_back(Step::Return(Reply(reply)));
        assert!(s.run(c.open(&mut f, &s, PROFILE.name)).is_err());
        assert_eq!(c.event(), None);
        assert_eq!(c.state(), State::Failed);
    }
}
