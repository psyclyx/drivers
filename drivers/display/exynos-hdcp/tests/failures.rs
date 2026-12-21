//! Authentication denials, malformed replies and receiver failures.
mod common;
use common::*;
use dp::hdcp::{Version, legacy as b, modern as r};
use dp_aux_model::Fault as WireFault;
use exynos_hdcp::{
    Controller, Error, Fault, Scratch, State, Unsupported, Wait,
    wire::{Command as Cmd, Operation as Op},
};
use exynos_hdcp_model::{Fault as F, Model, ModelConfig, Sink};
use hw::{Kind, time::us};

fn fail(a: &mut A, p: Model) -> (Error, Model) {
    let s = world();
    let mut scratch = Scratch::EMPTY;
    let mut cfg = fast();
    cfg.retries.modern = 1;
    cfg.retries.locality = 1;
    cfg.retries.link = 1;
    cfg.retries.repeater = 1;
    let mut c = Controller::new(p, &mut scratch, cfg).unwrap();
    s.run(c.connect(&s)).unwrap();
    let error = s
        .run_within(us(200), c.authenticate(&s, a, true))
        .unwrap()
        .unwrap_err();
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.session(), None);
    let p = finish(&s, c);
    (error, p)
}
#[test]
fn every_modern_or_legacy_service_denial_suppresses_output() {
    for modern in [false, true] {
        let mut calls = Vec::new();
        let upper = if modern { 17 } else { 8 };
        for index in 2..=upper {
            let mut p = Model::default();
            p.inject(index, F::Reject(0x3015));
            let mut a = aux(if modern {
                Sink::modern(Some(7))
            } else {
                Sink::legacy(Some(7))
            });
            let (error, peer) = fail(&mut a, p);
            let command = peer.calls[index];
            assert_eq!(
                error,
                Fault::Status {
                    command,
                    status: 0x3015
                }
                .into()
            );
            assert!(
                !peer.calls[index + 1..]
                    .iter()
                    .any(|c| matches!(c, Cmd::Set(Some(_))))
            );
            if index < upper - 1 {
                assert!(!peer.calls.contains(&Cmd::Set(Some(Version::V13))));
            }
            calls.push(command);
        }
        assert!(calls.contains(&Cmd::Protocol(if modern {
            Op::VerifyM
        } else {
            Op::VerifyV
        })));
    }
}
#[test]
fn refusal_never_downgrades_even_with_legacy_sink_bits() {
    let mut a = aux(Sink::modern(None));
    a.receiver.bytes.set(b::BCAPS, 1);
    let mut p = Model::default();
    p.inject(4, F::Reject(42));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(p, &mut scratch, fast()).unwrap();
    let s = world();
    s.run(c.connect(&s)).unwrap();
    let error = s.run(c.authenticate(&s, &mut a, true)).unwrap_err();
    assert_eq!(
        error,
        Fault::Status {
            command: Cmd::Protocol(Op::Certificate),
            status: 42
        }
        .into()
    );
    let p = finish(&s, c);
    assert!(!p.calls.contains(&Cmd::Protocol(Op::Selectors)));
    assert!(!a.events.iter().any(|v| v.request.address() == b::BCAPS));
}
#[test]
fn malformed_service_output_stops_before_wire_use() {
    for (index, field, value, op) in [
        (3, 4, 1, Op::Transmitter),
        (5, 8, 0, Op::Fresh),
        (8, 4, 0, Op::Challenge),
        (10, 4, 7, Op::Vector),
        (11, 24, 0, Op::Session),
        (13, 72, 1, Op::Streams),
        (13, 74, 2, Op::Streams),
        (13, 75, 2, Op::Streams),
    ] {
        let mut a = aux(Sink::modern(Some(0)));
        let mut p = Model::default();
        p.inject(index, F::Corrupt(field, value));
        let (error, peer) = fail(&mut a, p);
        assert_eq!(error, Fault::Output(op).into());
        assert!(!peer.calls.iter().any(|c| matches!(c, Cmd::Set(Some(_)))));
        assert_eq!(a.receiver.violations, 0);
    }
}
#[test]
fn trusted_demand_is_checked_again_before_cipher_enable() {
    let mut p = Model::default();
    p.inject(5, F::Argument(5));
    let (error, peer) = fail(&mut aux(Sink::legacy(None)), p);
    assert_eq!(error, Unsupported::Version.into());
    assert!(!peer.calls.contains(&Cmd::Set(Some(Version::V13))));
}
#[test]
fn cipher_readback_must_match_exactly() {
    let mut p = Model::default();
    p.inject(14, F::Argument(1));
    let (error, peer) = fail(&mut aux(Sink::modern(None)), p);
    assert_eq!(error, Fault::Cipher { wanted: 5, got: 1 }.into());
    assert_eq!(
        peer.calls[15..],
        [Cmd::Set(None), Cmd::Get, Cmd::Connect(false)]
    );
    let mut p = Model::new(ModelConfig {
        previous: Some(Version::V22),
        ..ModelConfig::default()
    });
    p.inject(2, F::Reject(1));
    let mut scratch = Scratch::EMPTY;
    let s = world();
    let mut c = Controller::new(p, &mut scratch, fast()).unwrap();
    assert_eq!(
        s.run(c.connect(&s)),
        Err(Fault::Cipher { wanted: 0, got: 5 }.into())
    );
    assert_eq!(c.session(), None);
    let peer = finish(&s, c);
    assert_eq!(
        peer.calls.iter().filter(|&&v| v == Cmd::Set(None)).count(),
        2
    );
}
#[test]
fn transient_locality_uses_a_fresh_challenge_and_rechecks() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    let mut p = Model::default();
    p.inject(9, F::Reject(11));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(p, &mut scratch, fast()).unwrap();
    authenticate(&s, &mut c, &mut a);
    let peer = finish(&s, c);
    assert_eq!(
        peer.calls[8..12],
        [
            Cmd::Protocol(Op::Challenge),
            Cmd::Protocol(Op::VerifyL),
            Cmd::Protocol(Op::Challenge),
            Cmd::Protocol(Op::VerifyL)
        ]
    );
    assert_eq!(a.receiver.bytes.get(r::RN), 2);
}
#[test]
fn legacy_retry_does_not_consume_the_fifo_twice() {
    let s = world();
    let mut a = aux(Sink::legacy(Some(7)));
    let mut p = Model::default();
    p.inject(4, F::Reject(22));
    p.inject(6, F::Reject(23));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(p, &mut scratch, fast()).unwrap();
    authenticate(&s, &mut c, &mut a);
    let peer = finish(&s, c);
    assert_eq!(a.receiver.consumed, 35);
    assert_eq!(
        peer.calls[4..8],
        [
            Cmd::Protocol(Op::VerifyR),
            Cmd::Protocol(Op::VerifyR),
            Cmd::Protocol(Op::VerifyV),
            Cmd::Protocol(Op::VerifyV)
        ]
    );
}
#[test]
fn topology_limits_and_older_downstream_are_blocked_before_list_access() {
    for flag in [1, 2, 4, 8] {
        let mut a = aux(Sink::modern(Some(1)));
        a.receiver.bytes.set(r::RX_INFO + 1, 0x10 | flag);
        let (error, _) = fail(&mut a, Model::default());
        assert!(matches!(error, Error::Device(Fault::Topology(_))));
        assert!(
            !a.events
                .iter()
                .any(|q| q.request.address() == r::RECEIVER_ID_LIST)
        );
    }
    for (base, v) in [(b::BINFO, 0x81), (b::BINFO + 1, 8)] {
        let mut a = aux(Sink::legacy(Some(1)));
        a.receiver.bytes.set(base, v);
        let (error, _) = fail(&mut a, Model::default());
        assert!(matches!(error, Error::Device(Fault::Topology(_))));
        assert_eq!(a.receiver.consumed, 0);
    }
}
#[test]
fn malformed_legacy_selectors_never_reach_verification() {
    for address in [b::BKSV, b::KSV_FIFO] {
        let mut a = aux(Sink::legacy(Some(1)));
        a.receiver.bytes.set(address, 0);
        let (error, p) = fail(&mut a, Model::default());
        assert_eq!(error, Fault::Selector.into());
        assert!(!p.calls.contains(&Cmd::Protocol(Op::VerifyV)));
    }
    let mut p = Model::default();
    p.inject(3, F::Corrupt(24, 0));
    let (error, _) = fail(&mut aux(Sink::legacy(None)), p);
    assert_eq!(error, Fault::Output(Op::Selectors).into());
}
#[test]
fn ready_with_link_failure_takes_priority_over_progress() {
    for (mut sink, status) in [(Sink::modern(None), 2 | 16), (Sink::legacy(None), 2 | 4)] {
        sink.status = Some(status);
        let (error, _) = fail(&mut aux(sink), Model::default());
        assert!(matches!(error,Error::Device(Fault::Sink(v)) if v.failed()));
    }
}
#[test]
fn status_timeouts_include_last_value_and_bound() {
    for (mut sink, status, label) in [
        (Sink::modern(None), 0, Wait::Hash),
        (Sink::legacy(Some(1)), 2, Wait::Selectors),
    ] {
        sink.status = Some(status);
        let (error, _) = fail(&mut aux(sink), Model::default());
        assert!(
            matches!(error,Error::Timeout{waiting_for,timeout} if waiting_for==label&&timeout.last==Some(u64::from(status))&&timeout.after==us(25))
        );
    }
}
#[test]
fn dpcd_error_retains_confirmed_prefix() {
    let mut a = aux(Sink::modern(None));
    a.inject(WireFault::After(5, Kind::Device));
    let (error, p) = fail(&mut a, Model::default());
    assert_eq!(
        error,
        Fault::Aux {
            address: r::CERT_RX,
            confirmed: 32,
            kind: Kind::Device
        }
        .into()
    );
    assert!(!p.calls.contains(&Cmd::Protocol(Op::Certificate)));
}
#[test]
fn temporary_receiver_error_restarts_authentication() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    a.inject(WireFault::Before(5, Kind::Timeout));
    let mut scratch = Scratch::EMPTY;
    let mut c = owner(&mut scratch);
    authenticate(&s, &mut c, &mut a);
    let p = finish(&s, c);
    assert_eq!(p.calls[3..5], [Cmd::Protocol(Op::Transmitter); 2]);
}
#[test]
fn loss_during_service_revokes_and_withholds_session() {
    let s = world();
    let mut a = aux(Sink::legacy(None));
    let mut scratch = Scratch::EMPTY;
    let mut c = owner(&mut scratch);
    authenticate(&s, &mut c, &mut a);
    a.vanish();
    assert_eq!(s.run(c.check(&s, &mut a)), Err(Error::Gone));
    assert_eq!(c.session(), None);
    assert_eq!(c.state(), State::Failed);
    finish(&s, c);
}

#[test]
fn unknown_modern_version_never_selects_legacy() {
    let mut a = aux(Sink::legacy(None));
    a.receiver.bytes.set(r::RX_CAPS, 3);
    a.receiver.bytes.set(r::RX_CAPS + 2, 2);
    let (e, p) = fail(&mut a, Model::default());
    assert_eq!(e, Unsupported::Version.into());
    assert!(!p.calls.contains(&Cmd::Protocol(Op::Selectors)));
}
