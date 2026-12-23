//! Serialized and split-phase APR exchanges, cancellation and late replies.
mod common;
use common::{Memory, config, id, sim};
use hw::{
    Kind,
    time::{ms, us},
};
use q6::{
    Layout, asm,
    avcs::{AVCS_CMD_GET_FWK_VERSION, Query},
};
use q6audio::{Controller, Error, Fault, Firmware, Invalid, Payload, State, Wait};
use q6audio_model::{Fault as Inject, Port};
#[test]
fn state_queries_backpressure_and_discovery() {
    let s = sim();
    let cfg = s.with_device(|m, _| {
        m.config().busy = 3;
        m.config().latency = 2;
        m.config().starting = 2;
        m.config().accepted = true;
        m.inject_on(AVCS_CMD_GET_FWK_VERSION, Inject::Stale);
        m.firmware()
    });
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    assert_eq!(c.state(), State::Attached);
    let mut port = Port(&s);
    assert_eq!(s.run(c.bind(&mut port).start(&s)), Ok(cfg));
    assert_eq!(c.firmware().adm, 3);
    assert_eq!(c.firmware().cvp, 2);
    assert_eq!(c.firmware().lsm, 3);
    assert_eq!(c.state(), State::Running);
    s.with_device(|model, _| {
        assert_eq!(
            model
                .responses
                .iter()
                .filter(|h| h.opcode == apr::RSP_ACCEPTED)
                .count(),
            4
        );
        assert_eq!(
            model
                .responses
                .iter()
                .filter(|h| !model.requests.iter().any(|r| r.header.token == h.token))
                .count(),
            1
        );
    });
    assert_eq!(s.with_device(|m, _| m.requests.len()), 4);
    assert!(s.now().as_nanos() >= us(200).as_nanos() as u64);
    c.stop(&s).unwrap();
    assert_eq!(c.state(), State::Stopped);
    s.run(c.bind(&mut port).start(&s)).unwrap();
    assert_eq!(s.with_device(|m, _| m.requests.len()), 6);
}
#[test]
fn an_answer_marked_as_an_event_counts() {
    let s = sim();
    s.with_device(|m, _| m.config().events = true);
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    s.run(c.bind(&mut Port(&s)).start(&s)).unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(s.with_device(|m, _| m.requests.len()), 2);
}
#[test]
fn readiness_timeout_does_not_wedge_the_probe() {
    let s = sim();
    s.with_device(|m, _| m.inject(Inject::Missing));
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    assert_eq!(s.with_device(|m, _| m.requests.len()), 3);
    assert_eq!(c.pending(), None);
    c.stop(&s).unwrap();
    c.after_reset(&s).unwrap();
    s.with_device(|m, _| m.config().state = 0);
    let result = s
        .run_within(ms(12), c.bind(&mut Port(&s)).start(&s))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Ready,
            ..
        })
    ));
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn unsupported_version_discovery_is_explicit() {
    let s = sim();
    let mut mem = Memory::default();
    let mut cfg = config();
    cfg.layout = Layout::Legacy;
    for fallback in [true, false] {
        s.with_device(|m, _| m.inject_on(AVCS_CMD_GET_FWK_VERSION, Inject::Reject(3)));
        cfg.legacy_fallback = fallback;
        let mut c = mem.attach(cfg);
        let result = s.run(c.bind(&mut Port(&s)).start(&s));
        if fallback {
            assert_eq!(result, Ok(Firmware::default()));
        } else {
            assert_eq!(result, Err(Error::Device(Fault::Status(3))));
        }
    }
}
#[test]
fn split_phase_preserves_queue_and_pending_ticket() {
    let s = sim();
    let mut scratch = [0; 512];
    let mut events = [None; 2];
    let mut c = Controller::new(config(), &mut scratch, &mut events).unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    s.run(client.start(&s)).unwrap();
    s.with_device(|m, _| {
        m.config().busy = 1;
        m.notify(id(), asm::ASM_SESSION_EVENT_RX_UNDERFLOW, &[]);
        m.notify(id(), asm::ASM_DATA_EVENT_WATERMARK, &42u32.to_le_bytes());
    });
    assert_eq!(client.try_submit(&s, &Query::State), Ok(None));
    let ticket = client.try_submit(&s, &Query::State).unwrap().unwrap();
    assert_eq!(
        client.try_submit(&s, &Query::Version),
        Err(Error::Invalid(Invalid::Busy))
    );
    let mut wrong = ticket;
    wrong.header.token += 1;
    assert_eq!(
        client.try_finish(&s, wrong),
        Err(Error::Invalid(Invalid::Ticket))
    );
    for event in [asm::Event::Underrun, asm::Event::Watermark(42)] {
        assert_eq!(client.try_finish(&s, ticket), Ok(None));
        assert_eq!(
            client.try_finish(&s, ticket),
            Err(Error::Invalid(Invalid::Full))
        );
        let n = client.pop().unwrap();
        assert_eq!(n.stream(), Some(id()));
        assert_eq!(n.payload, Payload::Stream(event));
        assert_eq!(client.channel().pending(), Some(ticket));
    }
    assert_eq!(
        client.try_finish(&s, ticket).unwrap().unwrap(),
        5u32.to_le_bytes()
    );
    assert_eq!(
        client.try_finish(&s, ticket),
        Err(Error::Invalid(Invalid::Ticket))
    );
    assert_eq!(client.channel().pending(), None);
}
#[test]
fn async_control_fails_closed_on_event_pressure() {
    let s = sim();
    let mut scratch = [0; 512];
    let mut events = [None; 2];
    let mut c = Controller::new(config(), &mut scratch, &mut events).unwrap();
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    s.run(client.start(&s)).unwrap();
    s.with_device(|m, _| m.notify(id(), asm::ASM_SESSION_EVENTX_OVERFLOW, &[]));
    assert_eq!(
        s.run(client.command(&s, &Query::State)),
        Err(Error::Device(Fault::Saturated))
    );
    assert_eq!(client.channel().state(), State::Failed);
    assert_eq!(
        client.pop().unwrap().payload,
        Payload::Stream(asm::Event::Overrun)
    );
    assert_eq!(client.channel().queued(), 0);
}
#[test]
fn published_timeout_and_cancellation_poison_the_channel() {
    for cancel in [false, true] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        let generation = c.generation();
        s.with_device(|m, _| m.inject(Inject::Missing));
        let mut port = Port(&s);
        let mut client = c.bind(&mut port);
        let outcome = s.run_within(
            if cancel { us(60) } else { ms(1) },
            client.command(&s, &Query::State),
        );
        if cancel {
            assert!(outcome.is_none());
            assert!(client.channel().interrupted().is_some());
        } else {
            assert!(matches!(
                outcome,
                Some(Err(Error::Timeout {
                    waiting_for: Wait::Reply,
                    ..
                }))
            ));
        }
        assert_eq!(s.with_device(|m, _| m.requests.len()), 3);
        assert_eq!(client.channel().state(), State::Failed);
        assert_eq!(
            s.run(client.command(&s, &Query::State)),
            Err(Error::Invalid(Invalid::State))
        );
        s.with_device(|m, _| m.reset());
        c.after_reset(&s).unwrap();
        assert_eq!(c.generation(), generation + 1);
        assert_eq!(c.state(), State::Attached);
        assert_eq!(c.firmware(), Firmware::default());
        s.run(c.bind(&mut port).start(&s)).unwrap();
    }
}
#[test]
fn send_timeout_preserves_healthy_link() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    s.with_device(|m, _| m.config().busy = 100);
    let mut port = Port(&s);
    let mut client = c.bind(&mut port);
    let err = s.run(client.command(&s, &Query::State)).unwrap_err();
    assert!(matches!(
        err,
        Error::Timeout {
            waiting_for: Wait::Space,
            ..
        }
    ));
    assert_eq!(client.channel().state(), State::Running);
    assert_eq!(client.channel().pending(), None);
    s.with_device(|m, _| m.config().busy = 0);
    assert_eq!(
        s.run(client.command(&s, &Query::State)).unwrap(),
        [5, 0, 0, 0]
    );
}
#[test]
fn service_failure_is_distinct_from_lost_envelope() {
    for (fault, kind, stage) in [
        (Inject::Reject(5), Kind::Device, State::Running),
        (Inject::Length, Kind::Device, State::Failed),
        (Inject::Reset, Kind::Device, State::Failed),
        (Inject::Gone, Kind::Gone, State::Failed),
    ] {
        let s = sim();
        let mut mem = Memory::default();
        let mut c = mem.start(&s);
        s.with_device(|m, _| m.inject(fault));
        let err = s
            .run(c.bind(&mut Port(&s)).command(&s, &Query::State))
            .unwrap_err();
        assert_eq!(err.kind(), kind);
        assert_eq!(c.state(), stage);
        assert_eq!(c.interrupted().is_some(), stage == State::Failed);
        assert_eq!(c.pending(), None);
    }
}
#[test]
fn validates_scratch_queue_and_untrusted_lengths() {
    struct Corrupt;
    impl ipc::Packet for Corrupt {
        type Error = Kind;
        fn try_send(&mut self, _: &[u8]) -> Result<bool, Kind> {
            Ok(true)
        }
        fn try_recv(&mut self, _: &mut [u8]) -> Result<Option<usize>, Kind> {
            Ok(Some(usize::MAX))
        }
    }
    assert!(Controller::new(config(), &mut [0; 27], &mut [None; 2]).is_err());
    assert!(Controller::new(config(), &mut [0; 32], &mut [None; 1]).is_err());
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.attach(config());
    assert_eq!(
        s.run(c.bind(&mut Corrupt).start(&s)),
        Err(Error::Device(Fault::Length))
    );
    assert_eq!(c.state(), State::Failed);
}
#[test]
fn interrupted_command_cannot_be_completed_on_a_new_binding() {
    let s = sim();
    let mut mem = Memory::default();
    let mut c = mem.start(&s);
    let mut port = Port(&s);
    let original = c.generation();
    s.with_device(|m, _| m.vanish());
    let err = c.bind(&mut port).try_submit(&s, &Query::State).unwrap_err();
    assert_eq!(err.kind(), Kind::Gone);
    let old = c.interrupted().unwrap();
    assert_eq!(old.generation, original);
    assert_eq!(c.pending(), None);
    c.lost(&s);
    assert_eq!(c.interrupted(), Some(old));
    s.with_device(|m, _| *m = q6audio_model::Model::default());
    c.after_reset(&s).unwrap();
    assert_eq!(c.interrupted(), None);
    let mut client = c.bind(&mut port);
    s.run(client.start(&s)).unwrap();
    let current = client.try_submit(&s, &Query::State).unwrap().unwrap();
    assert_ne!(old.generation, current.generation);
    assert_ne!(old.header.token, current.header.token);
    assert_eq!(
        client.try_finish(&s, old),
        Err(Error::Invalid(Invalid::Ticket))
    );
    assert_eq!(
        client.try_finish(&s, current).unwrap().unwrap(),
        5u32.to_le_bytes()
    );
    c.stop(&s).unwrap();
}
