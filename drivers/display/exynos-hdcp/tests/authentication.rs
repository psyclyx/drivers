//! Complete trusted exchanges, receiver topology and link service.
mod common;
use common::*;
use dp::hdcp::{Version, legacy as b, modern as r};
use exynos_hdcp::{
    Action, Config, Controller, Error, Fault, Invalid, Policy, Scratch, State, Unsupported,
    wire::{Command as Cmd, Operation as Op},
};
use exynos_hdcp_model::{Model, ModelConfig, Sink};
use hw::time::ms;

#[test]
fn linux_timing_and_modern_service_order() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(Model::default(), &mut scratch, Config::LINUX).unwrap();
    let start = s.now();
    let session = authenticate(&s, &mut c, &mut a);
    assert_eq!(s.now().since(start), ms(5000 + 110 + 16 + 200));
    assert_eq!(session.version, Version::V22);
    assert_eq!(session.topology, None);
    assert_eq!(a.receiver.violations, 0);
    assert_eq!(a.receiver.bytes.get(r::EDKEY_KS), 0x17);
    assert_eq!(a.receiver.bytes.get(r::RIV), 0x16);
    assert!(
        a.events
            .iter()
            .any(|e| e.request.address() == r::STREAM_TYPE)
    );
    let p = finish(&s, c);
    assert_eq!(
        p.calls,
        [
            Cmd::Connect(true),
            Cmd::Get,
            Cmd::Demand,
            Cmd::Protocol(Op::Transmitter),
            Cmd::Protocol(Op::Certificate),
            Cmd::Protocol(Op::Fresh),
            Cmd::Protocol(Op::VerifyH),
            Cmd::Protocol(Op::Pair),
            Cmd::Protocol(Op::Challenge),
            Cmd::Protocol(Op::VerifyL),
            Cmd::Protocol(Op::Vector),
            Cmd::Protocol(Op::Session),
            Cmd::Demand,
            Cmd::Set(Some(Version::V22)),
            Cmd::Get,
            Cmd::Set(None),
            Cmd::Get,
            Cmd::Connect(false)
        ]
    );
}

#[test]
fn stored_pairing_and_miss_use_distinct_paths() {
    for stored in [false, true] {
        let s = world();
        let mut sink = Sink::modern(None);
        sink.delay = 2;
        let mut a = aux(sink);
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(
            Model::new(ModelConfig {
                stored,
                ..ModelConfig::default()
            }),
            &mut scratch,
            Config {
                reuse_pairing: true,
                ..fast()
            },
        )
        .unwrap();
        authenticate(&s, &mut c, &mut a);
        let p = finish(&s, c);
        assert!(p.calls.contains(&Cmd::Protocol(Op::Lookup)));
        for op in [Op::Fresh, Op::Pair] {
            assert_eq!(p.calls.contains(&Cmd::Protocol(op)), !stored);
        }
        for addr in [r::EKH_KM_WR, r::M, r::EKPUB_KM, r::EKH_KM_RD] {
            assert_eq!(
                a.events.iter().any(|e| e.request.address() == addr),
                stored == matches!(addr, r::EKH_KM_WR | r::M)
            );
        }
        assert_eq!(a.receiver.violations, 0);
    }
}

#[test]
fn zero_and_maximum_repeater_lists() {
    for n in [0, 31] {
        let s = world();
        let mut a = aux(Sink::modern(Some(n)));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(Model::default(), &mut scratch, Config::LINUX).unwrap();
        let start = s.now();
        let topology = authenticate(&s, &mut c, &mut a).topology.unwrap();
        assert_eq!(s.now().since(start), ms(5000 + 110 + 16 + 220 + 200));
        assert_eq!(topology.count(), n);
        assert_eq!(topology.depth(), 1);
        let count: usize = a
            .events
            .iter()
            .filter(|e| (r::RECEIVER_ID_LIST..r::V).contains(&e.request.address()))
            .map(|e| usize::from(e.request.count()))
            .sum();
        assert_eq!(count, usize::from(n) * 5);
        assert_eq!(a.receiver.bytes.get(r::V), 0x18);
        assert_eq!(a.receiver.bytes.get(r::K + 1), 1);
        assert!(
            !a.events
                .iter()
                .any(|e| e.request.address() == r::STREAM_TYPE)
        );
        assert_eq!(s.run(c.check(&s, &mut a)), Ok(Action::Unchanged));
        finish(&s, c);
    }
}
#[test]
fn legacy_fifo_drains_in_groups_of_three_selectors() {
    for n in [0, 1, 3, 4, 127] {
        let s = world();
        let mut a = aux(Sink::legacy(Some(n)));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(Model::default(), &mut scratch, Config::LINUX).unwrap();
        let start = s.now();
        let session = authenticate(&s, &mut c, &mut a);
        assert!(s.now().since(start) >= ms(5100));
        assert_eq!(session.version, Version::V13);
        assert_eq!(session.topology.unwrap().count(), n);
        assert_eq!(a.receiver.consumed, usize::from(n) * 5);
        assert_eq!(
            a.events
                .iter()
                .filter(|e| e.request.address() == b::KSV_FIFO)
                .count(),
            usize::from(n).div_ceil(3)
        );
        assert_eq!(a.receiver.violations, 0);
        let p = finish(&s, c);
        assert_eq!(
            p.calls[3..6],
            [
                Cmd::Protocol(Op::Selectors),
                Cmd::Protocol(Op::VerifyR),
                Cmd::Protocol(Op::VerifyV)
            ]
        );
    }
}
#[test]
fn topology_change_revalidates_list_and_stream_without_rekey() {
    let s = world();
    let mut a = aux(Sink::modern(Some(1)));
    let mut scratch = Scratch::EMPTY;
    let mut c = owner(&mut scratch);
    authenticate(&s, &mut c, &mut a);
    a.receiver.bytes.set(r::RX_STATUS, 1);
    a.receiver.bytes.set(r::RX_INFO + 1, 0x40);
    assert_eq!(s.run(c.check(&s, &mut a)), Ok(Action::Topology));
    assert_eq!(c.session().unwrap().topology.unwrap().count(), 4);
    let p = finish(&s, c);
    assert_eq!(
        p.calls
            .iter()
            .filter(|&&v| v == Cmd::Protocol(Op::Receivers))
            .count(),
        2
    );
    assert_eq!(
        p.calls
            .iter()
            .filter(|&&v| v == Cmd::Set(Some(Version::V22)))
            .count(),
        1
    );
}
#[test]
fn status_revokes_before_issuing_fresh_authentication() {
    for (sink, bit) in [
        (Sink::modern(None), 16),
        (Sink::legacy(None), 4),
        (Sink::modern(Some(4)), 8),
    ] {
        let s = world();
        let mut a = aux(sink);
        let mut scratch = Scratch::EMPTY;
        let mut c = owner(&mut scratch);
        authenticate(&s, &mut c, &mut a);
        a.receiver.status = Some(bit | 1);
        assert!(matches!(
            s.run(c.check(&s, &mut a)),
            Ok(Action::Revoked { retry: true, .. })
        ));
        assert_eq!(c.session(), None);
        assert_eq!(c.state(), State::Idle);
        a.receiver.status = None;
        s.run(c.authenticate(&s, &mut a, true)).unwrap().unwrap();
        assert_eq!(c.attempts(), 2);
        let p = finish(&s, c);
        assert_eq!(p.calls.iter().filter(|&&v| v == Cmd::Set(None)).count(), 2);
    }
}
#[test]
fn demand_can_require_stronger_protection_but_never_weakens_policy() {
    for (policy, demand) in [
        (Policy::Require22, 0),
        (Policy::Prefer22, 2),
        (Policy::Prefer22, 5),
        (Policy::LegacyOnly, 5),
    ] {
        let s = world();
        let mut a = aux(Sink::legacy(None));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(
            Model::new(ModelConfig {
                demand,
                ..ModelConfig::default()
            }),
            &mut scratch,
            Config { policy, ..fast() },
        )
        .unwrap();
        s.run(c.connect(&s)).unwrap();
        assert_eq!(
            s.run(c.authenticate(&s, &mut a, true)),
            Err(Unsupported::Version.into())
        );
        assert_eq!(c.session(), None);
        assert!(!a.events.iter().any(|e| e.request.address() == b::AKSV));
        finish(&s, c);
    }
}
#[test]
fn firmware_irq_and_nonsecure_request() {
    for demand in [0, 1, 5] {
        let s = world();
        let mut a = aux(Sink::modern(None));
        let mut scratch = Scratch::EMPTY;
        let mut c = Controller::new(
            Model::new(ModelConfig {
                demand,
                ..ModelConfig::default()
            }),
            &mut scratch,
            fast(),
        )
        .unwrap();
        s.run(c.connect(&s)).unwrap();
        let r = s.run(c.authenticate(&s, &mut a, false)).unwrap();
        assert_eq!(r.is_some(), demand != 0);
        if demand == 0 {
            assert_eq!(c.attempts(), 0);
            assert_eq!(a.events.len(), 0);
            assert_eq!(c.state(), State::Idle);
            s.run(c.authenticate(&s, &mut a, true)).unwrap().unwrap();
        }
        finish(&s, c);
    }
}
#[test]
fn unknown_service_requirement_is_never_accepted() {
    let s = world();
    let mut a = aux(Sink::modern(None));
    let mut scratch = Scratch::EMPTY;
    let mut c = Controller::new(
        Model::new(ModelConfig {
            demand: 7,
            ..ModelConfig::default()
        }),
        &mut scratch,
        fast(),
    )
    .unwrap();
    s.run(c.connect(&s)).unwrap();
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Unsupported::Demand(7).into())
    );
    assert_eq!(a.events.len(), 0);
    finish(&s, c);
}
#[test]
fn connection_budget_survives_logical_disconnect() {
    let s = world();
    let mut a = aux(Sink::legacy(None));
    let mut scratch = Scratch::EMPTY;
    let mut cfg = fast();
    cfg.policy = Policy::LegacyOnly;
    cfg.retries.connection = 1;
    let mut c = Controller::new(Model::default(), &mut scratch, cfg).unwrap();
    authenticate(&s, &mut c, &mut a);
    assert!(!a.events.iter().any(|e| e.request.address() == r::RX_CAPS));
    a.receiver.status = Some(4);
    assert!(matches!(
        s.run(c.check(&s, &mut a)),
        Ok(Action::Revoked { retry: false, .. })
    ));
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Fault::Attempts.into())
    );
    s.run(c.disconnect(&s)).unwrap();
    s.run(c.connect(&s)).unwrap();
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Fault::Attempts.into())
    );
    s.run(c.disconnect(&s)).unwrap();
    c.unplug().unwrap();
    a.receiver.status = None;
    authenticate(&s, &mut c, &mut a);
    finish(&s, c);
}
#[test]
fn lifecycle_and_configuration_rejections() {
    let s = world();
    let mut a = aux(Sink::legacy(None));
    let mut scratch = Scratch::EMPTY;
    let mut bad = fast();
    bad.retries.locality = 0;
    assert!(matches!(
        Controller::new(Model::default(), &mut scratch, bad),
        Err(Error::Invalid(Invalid::Timing))
    ));
    bad = fast();
    bad.timeouts.hash.poll = core::time::Duration::ZERO;
    assert!(matches!(
        Controller::new(Model::default(), &mut scratch, bad),
        Err(Error::Invalid(Invalid::Timing))
    ));
    let mut c = owner(&mut scratch);
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Invalid::State.into())
    );
    assert_eq!(s.run(c.check(&s, &mut a)), Err(Invalid::State.into()));
    s.run(c.disconnect(&s)).unwrap();
    authenticate(&s, &mut c, &mut a);
    assert_eq!(c.unplug(), Err(Invalid::State.into()));
    assert_eq!(s.run(c.connect(&s)), Err(Invalid::State.into()));
    assert_eq!(
        s.run(c.authenticate(&s, &mut a, true)),
        Err(Invalid::State.into())
    );
    finish(&s, c);
}
