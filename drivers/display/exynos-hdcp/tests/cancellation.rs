//! Cancellation before and after message publication.
mod common;
use common::*;
use dp::hdcp::Version;
use dp_aux_model::{Model as Adapter, ModelConfig as Timing};
use exynos_hdcp::{
    Controller, Error, Fault, Invalid, Scratch, State, Wait,
    wire::{Command as Cmd, Operation as Op},
};
use exynos_hdcp_model::{Fault as F, Model, ModelConfig, Sink};
use gsa::Phase;
use hw::{
    Kind,
    time::{ms, us},
};

#[test]
fn every_published_request_can_be_drained_without_resubmission() {
    let mut expected = vec![];
    for index in (0..=21).rev() {
        let s = world();
        let mut a = aux(Sink::modern(Some(3)));
        let mut peer = Model::default();
        peer.inject(index, F::Late(1));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
        let result = s.run_within(us(1), async {
            c.connect(&s).await?;
            c.authenticate(&s, &mut a, true).await?;
            c.disconnect(&s).await
        });
        if index == 21 {
            assert_eq!(result, Some(Ok(())));
            expected = c.into_port().calls;
            assert_eq!(expected.len(), 21);
            continue;
        }
        assert_eq!(result, None, "request {index}");
        assert_eq!(c.phase(), Phase::Waiting);
        assert_eq!(c.pending(), Some(expected[index]));
        assert_eq!(c.session(), None);
        let peer = finish(&s, c);
        assert_eq!(peer.calls[..=index], expected[..=index]);
        let suffix = &peer.calls[index + 1..];
        let want = match index {
            0 | 1 | 16 | 17 => &expected[18..],
            18..=20 => &expected[index + 1..],
            _ => &expected[20..],
        };
        assert_eq!(suffix, want, "request {index}");
    }
}
#[test]
fn cancelled_connect_reconciles_an_inherited_cipher() {
    for previous in [Version::V13, Version::V22] {
        for (fault, published) in [(F::Busy(1), false), (F::Late(1), true)] {
            let s = world();
            let mut peer = Model::new(ModelConfig {
                previous: Some(previous),
                ..ModelConfig::default()
            });
            peer.inject(0, fault);
            let mut scratch = Scratch::EMPTY;
            let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
            assert_eq!(s.run_within(us(1), c.connect(&s)), None);
            assert_eq!(c.session(), None);
            let peer = finish(&s, c);
            assert_eq!(peer.calls.contains(&Cmd::Connect(true)), published);
            assert_eq!(
                peer.calls[usize::from(published)..],
                [Cmd::Set(None), Cmd::Get, Cmd::Connect(false)]
            );
        }
    }
}

#[test]
fn cancellation_while_unsent_never_publishes_stale_payload() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    let mut peer = Model::default();
    peer.inject(4, F::Busy(1));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
    s.run(c.connect(&s)).unwrap();
    assert_eq!(s.run_within(us(1), c.authenticate(&s, &mut a, true)), None);
    assert_eq!(c.phase(), Phase::Queued);
    assert_eq!(c.pending(), Some(Cmd::Protocol(Op::Certificate)));
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Invalid::State.into())
    );
    let peer = finish(&s, c);
    assert_eq!(peer.calls.len(), 5);
    assert_eq!(peer.calls[4], Cmd::Connect(false));
}
#[test]
fn send_and_reply_timeouts_keep_distinct_recovery_paths() {
    for (injection, phase, label) in [
        (F::Busy(7), Phase::Queued, Wait::Send),
        (F::Late(7), Phase::Waiting, Wait::Reply),
    ] {
        let s = world();
        let mut peer = Model::default();
        peer.inject(0, injection);
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
        assert!(
            matches!(s.run(c.connect(&s)),Err(Error::Timeout{waiting_for,timeout}) if waiting_for==label && timeout.after==us(25))
        );
        assert_eq!(c.phase(), phase);
        let peer = finish(&s, c);
        assert_eq!(
            peer.calls.contains(&Cmd::Connect(true)),
            phase == Phase::Waiting
        );
    }
}
#[test]
fn cancelled_aux_and_status_checks_hide_session_immediately() {
    let s = world();
    let mut a = Adapter::new(Sink::modern(None), Timing { latency: us(5) });
    let mut scratch = Scratch::EMPTY;
    let mut c = owner(&mut scratch);
    s.run(c.connect(&s)).unwrap();
    assert_eq!(s.run_within(us(19), c.authenticate(&s, &mut a, true)), None);
    assert_eq!(c.state(), State::Authenticating);
    assert_eq!(c.session(), None);
    s.run(c.disconnect(&s)).unwrap();
    authenticate(&s, &mut c, &mut a);
    assert_eq!(s.run_within(us(1), c.check(&s, &mut a)), None);
    assert_eq!(c.session(), None);
    assert_eq!(c.state(), State::Checking);
    finish(&s, c);
}
#[test]
fn wrong_headers_and_transport_failures_poison_the_endpoint() {
    for fault in [
        F::Length(0),
        F::Length(12),
        F::Length(16),
        F::Length(1035),
        F::Length(1037),
        F::Corrupt(0, 9),
        F::WrongCommand,
        F::Lost(Kind::Device),
        F::Receive(Kind::Timeout),
    ] {
        let s = world();
        let mut a = aux(Sink::modern(None));
        let mut peer = Model::default();
        peer.inject(4, fault);
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
        s.run(c.connect(&s)).unwrap();
        let error = s.run(c.authenticate(&s, &mut a, true)).unwrap_err();
        assert!(matches!(
            error,
            Error::Device(Fault::Port(_) | Fault::Reply(_))
        ));
        assert_eq!(c.session(), None);
        assert_eq!(c.phase(), Phase::Failed);
        assert_eq!(s.run(c.disconnect(&s)), Err(Fault::Channel.into()));
        assert_eq!(c.into_port().calls.len(), 5);
    }
}
#[test]
fn lost_enable_response_requires_rebinding_and_explicit_revocation() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    let mut peer = Model::default();
    peer.inject(13, F::Lost(Kind::Gone));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
    s.run(c.connect(&s)).unwrap();
    assert_eq!(s.run(c.authenticate(&s, &mut a, true)), Err(Error::Gone));
    assert_eq!(c.session(), None);
    let tries = c.attempts();
    let old = c.into_port();
    assert_eq!(old.encryption(), Some(Version::V22));
    let peer = Model::new(ModelConfig {
        previous: old.encryption(),
        ..ModelConfig::default()
    });
    let mut replacement = Controller::recover(&s, peer, &mut scratch, fast(), tries).unwrap();
    assert_eq!(replacement.attempts(), 1);
    assert_eq!(s.run(replacement.connect(&s)), Err(Invalid::State.into()));
    let peer = finish(&s, replacement);
    assert_eq!(peer.calls, [Cmd::Set(None), Cmd::Get, Cmd::Connect(false)]);
}
#[test]
fn disable_readback_disagreement_must_be_resolved() {
    let s = world();
    let mut peer = Model::default();
    peer.inject(16, F::Argument(5));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
    authenticate(&s, &mut c, &mut aux(Sink::modern(None)));
    assert_eq!(
        s.run(c.disconnect(&s)),
        Err(Fault::Cipher { wanted: 0, got: 5 }.into())
    );
    assert_eq!(c.state(), State::Stopping);
    assert_eq!(c.session(), None);
    let peer = finish(&s, c);
    assert_eq!(
        peer.calls[15..],
        [
            Cmd::Set(None),
            Cmd::Get,
            Cmd::Set(None),
            Cmd::Get,
            Cmd::Connect(false)
        ]
    );
}
#[test]
fn removed_at_each_service_command() {
    for index in 0..21 {
        let s = world();
        let mut a = aux(Sink::modern(Some(5)));
        let mut peer = Model::default();
        peer.inject(index, F::Gone);
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(peer, &mut scratch, fast()).unwrap();
        let result = s.run_within(ms(1), async {
            c.connect(&s).await?;
            c.authenticate(&s, &mut a, true).await?;
            c.disconnect(&s).await
        });
        assert_eq!(result, Some(Err(Error::Gone)), "request {index}");
        assert_eq!(c.session(), None);
        assert_eq!(c.phase(), Phase::Failed);
        assert_eq!(c.into_port().calls.len(), index);
    }
}
