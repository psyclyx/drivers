//! Cold, warm, partial and diagnostic transitions.
mod common;
use common::*;
use gpio::Line;
use hw::time::{ms, us};
use s51xx_power::{
    Boot, Config, Controller, Error, Fault, Flags as F, Function as Fn, Invalid, Link,
    Operation as Op, Request as R, Reset, Resources, Signal as S, Speed, State, Unsupported, Wait,
};
use s51xx_power_model::{Action, Fault as Inject, ModelConfig};

#[test]
fn validate_settings() {
    let mut cfg = Config::new(ModelConfig::default().pins());
    cfg.pins.power = Line {
        pin: S::Active,
        active_low: true,
    };
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Pin(S::Active)))
    ));
    cfg.pins = ModelConfig::default().pins();
    cfg.flags = F::WATCH_WARM;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Policy))
    ));
    cfg.flags |= F::VOICE;
    cfg.timeouts.warm.poll = ms(0);
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Policy))
    ));
}
#[test]
fn cold_order_and_duplicate_delays() {
    for invert in [false, true] {
        let cfg = ModelConfig {
            invert,
            ..ModelConfig::default()
        };
        let (s, mut c, mut m) = world_with(
            cfg,
            &Config {
                flags: F::DCXO,
                ..Config::new(cfg.pins())
            },
        );
        apply(&s, &mut c, &mut m, Op::Start);
        assert_eq!(s.now().since(hw::Instant::ZERO), ms(40));
        assert_eq!(
            writes(&m),
            [
                (S::Active, true),
                (S::Dump, false),
                (S::Partial, false),
                (S::Wake, true),
                (S::Wake, false),
                (S::Reset, true),
                (S::Warm, true),
                (S::Power, false),
                (S::Pmic, true),
                (S::Pmic, false),
                (S::Power, true),
                (S::Reset, false),
                (S::Warm, false)
            ]
        );
        assert_eq!(requests(&m), []);
        assert!(m.level(S::Hold));
        m.clear();
        let start = s.now();
        apply(&s, &mut c, &mut m, Op::Reset(Reset::Cold));
        assert_eq!(s.now().since(start), ms(320));
        let ops = m.log();
        let clock = ops
            .iter()
            .position(|e| e.action == Action::Request(R::ClockRestart))
            .unwrap();
        assert_eq!(ops[clock - 1].action, Action::Set(S::Reset, true));
        assert_eq!(ops[clock + 1].action, Action::Set(S::Warm, true));
        shutdown(&s, &mut c, &mut m);
        m.clear();
        apply(&s, &mut c, &mut m, Op::Start);
        assert_eq!(requests(&m), [R::ClockRestart]);
    }
}
#[test]
fn two_line_variant_uses_short_gap() {
    let cfg = ModelConfig::default();
    let mut settings = Config::new(cfg.pins());
    settings.pins.warm = None;
    settings.pins.partial = None;
    let (s, mut c, mut m) = world_with(cfg, &settings);
    apply(&s, &mut c, &mut m, Op::Start);
    assert_eq!(s.now().since(hw::Instant::ZERO), us(100_050));
    assert_eq!(
        writes(&m),
        [
            (S::Active, true),
            (S::Dump, false),
            (S::Reset, true),
            (S::Power, false),
            (S::Power, true),
            (S::Reset, false)
        ]
    );
    for (reset, signal) in [(Reset::Warm, S::Warm), (Reset::Partial, S::Partial)] {
        assert_eq!(
            s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::Reset(reset))),
            Err(Unsupported::Signal(signal).into())
        );
        assert_eq!(c.state(), State::Powered);
    }
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn boot_switches_width_while_preserving_reservations() {
    let (s, mut c, mut m) = rom(F::NONE);
    assert_eq!(
        requests(&m),
        [
            R::Access(true),
            R::Root(Some(Link::Rom)),
            R::Function(Fn::Attach),
            R::Vectors(true)
        ]
    );
    m.clear();
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Normal));
    assert_eq!(
        requests(&m),
        [
            R::Vectors(false),
            R::Function(Fn::Suspend),
            R::Root(None),
            R::Root(Some(Link::Runtime(Speed::Maximum))),
            R::Function(Fn::RestoreRuntime),
            R::Vectors(true),
            R::LinkAck
        ]
    );
    assert_eq!(c.state(), State::Booting);
    assert!(c.blocks_suspend());
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn awake_peer_keeps_early_link() {
    let (s, mut c, mut m) = rom(F::NONE);
    m.schedule(S::PeerWake, ms(5));
    m.clear();
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Normal));
    assert_eq!(requests(&m), []);
    assert_eq!(c.resources().root, Some(Link::Rom));
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn external_image_checks_wake_before_assignment() {
    let (s, mut c, mut m) = world(F::NONE);
    apply(&s, &mut c, &mut m, Op::Start);
    m.signal(S::PeerWake, true);
    let start = s.now();
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Normal));
    assert_eq!(s.now().since(start), ms(220));
    assert_eq!(c.state(), State::Booting);
    assert_eq!(c.resources().root, Some(Link::Rom));
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn partial_preserves_the_session() {
    let (s, mut c, mut m) = online(F::PMIC | F::DCXO);
    m.clear();
    m.signal(S::PeerWake, false);
    apply(&s, &mut c, &mut m, Op::Reset(Reset::Partial));
    assert_eq!(
        writes(&m),
        [
            (S::Wake, false),
            (S::Dump, false),
            (S::Partial, true),
            (S::Partial, false),
            (S::Active, true)
        ]
    );
    assert_eq!(
        c.resources(),
        Resources {
            assigned: true,
            access: true,
            ..Resources::default()
        }
    );
    assert_eq!(
        s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::Rom)),
        Err(Invalid::State.into())
    );
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Partial));
    assert_eq!(c.state(), State::Dump);
    assert!(!requests(&m).contains(&R::PmicReset));
    assert_eq!(requests(&m).last(), Some(&R::LinkAck));
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn warm_before_pmic_and_boot_restore() {
    let (s, mut c, mut m) = online(F::PMIC | F::DCXO | F::REQUIRE_WARM_ACK);
    m.clear();
    apply(&s, &mut c, &mut m, Op::Reset(Reset::Warm));
    assert_eq!(
        writes(&m),
        [
            (S::Wake, false),
            (S::Dump, false),
            (S::Pmic, false),
            (S::Warm, true),
            (S::Pmic, true),
            (S::Warm, false),
            (S::Active, true)
        ]
    );
    let log = m.log();
    let trigger = log
        .iter()
        .find(|e| e.action == Action::Set(S::Warm, true))
        .unwrap();
    let command = log
        .iter()
        .find(|e| e.action == Action::Request(R::PmicReset))
        .unwrap();
    assert_eq!(command.time.since(trigger.time), ms(53));
    assert!(!requests(&m).contains(&R::ClockRestart));
    m.clear();
    apply(&s, &mut c, &mut m, Op::Rom);
    assert_eq!(
        requests(&m),
        [
            R::Root(Some(Link::Rom)),
            R::Function(Fn::RestoreBoot),
            R::Vectors(true)
        ]
    );
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn stale_warm_ack_gets_a_guard_interval() {
    let (s, mut c, mut m) = world(F::NONE);
    apply(&s, &mut c, &mut m, Op::Start);
    m.signal(S::WarmAck, true);
    let start = s.now();
    apply(&s, &mut c, &mut m, Op::Reset(Reset::Warm));
    assert_eq!(s.now().since(start), ms(251));
}
#[test]
fn warm_ack_timeout_can_be_strict_or_best_effort() {
    for strict in [true, false] {
        let cfg = ModelConfig {
            warm: None,
            ..Default::default()
        };
        let mut settings = Config::new(cfg.pins());
        if strict {
            settings.flags |= F::REQUIRE_WARM_ACK;
        }
        let (s, mut c, mut m) = world_with(cfg, &settings);
        apply(&s, &mut c, &mut m, Op::Start);
        let result = s
            .run_within(
                ms(400),
                c.apply(
                    &s,
                    &mut m.clone(),
                    &mut m.provider(),
                    Op::Reset(Reset::Warm),
                ),
            )
            .unwrap();
        if strict {
            assert!(matches!(
                result,
                Err(Error::Timeout {
                    waiting_for: Wait::Warm,
                    ..
                })
            ));
            assert!(m.level(S::Warm));
            m.signal(S::WarmAck, true);
            s.run(c.resume(&s, &mut m.clone(), &mut m.provider()))
                .unwrap();
        } else {
            result.unwrap();
        }
        assert_eq!(c.state(), State::Powered);
        shutdown(&s, &mut c, &mut m);
    }
}
#[test]
fn dump_notification_does_not_retrigger() {
    let (s, mut c, mut m) = online(F::DUMP_TOGGLE | F::PMIC);
    m.clear();
    let start = s.now();
    for _ in 0..2 {
        apply(&s, &mut c, &mut m, Op::AnnounceDump);
    }
    assert_eq!(
        writes(&m),
        [
            (S::Dump, true),
            (S::Active, false),
            (S::Active, true),
            (S::Dump, true)
        ]
    );
    assert_eq!(s.now().since(start), ms(60));
    apply(
        &s,
        &mut c,
        &mut m,
        Op::Reset(Reset::Dump {
            silent: false,
            cold: true,
        }),
    );
    assert!(requests(&m).contains(&R::PmicReset));
    apply(&s, &mut c, &mut m, Op::Rom);
    m.clear();
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Dump));
    assert_eq!(c.state(), State::Dump);
    assert!(!requests(&m).contains(&R::LinkAck));
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn shutdown_stops_clock_even_without_active_response() {
    let (s, mut c, mut m) = rom(F::DCXO | F::LINK_FIRST);
    m.clear();
    let start = s.now();
    apply(&s, &mut c, &mut m, Op::Shutdown);
    assert!(s.now().since(start) >= ms(3050));
    assert_eq!(
        requests(&m),
        [
            R::Vectors(false),
            R::Function(Fn::Suspend),
            R::ClockShutdown,
            R::Root(None),
            R::Function(Fn::Detach),
            R::Access(false)
        ]
    );
    assert_eq!(c.resources(), Resources::default());
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn pin_faults_and_removal() {
    let (s, mut c, m) = world(F::NONE);
    m.inject(Inject::Ignore(S::Power));
    assert_eq!(
        s.run(c.start(&s, &mut m.clone(), &mut m.provider())),
        Err(Fault::Readback(S::Power).into())
    );
    m.inject(Inject::None);
    s.run(c.resume(&s, &mut m.clone(), &mut m.provider()))
        .unwrap();
    m.vanish();
    assert_eq!(
        s.run(c.stop(&s, &mut m.clone(), &mut m.provider())),
        Err(Error::Gone)
    );
    c.release_removed(&s);
    assert_eq!(c.state(), State::Stopped);
    assert_eq!(c.resources(), Resources::default());
}

#[test]
fn ignored_direction_preload_is_detected_before_power_up() {
    let (_, c, mut m) = world(F::NONE);
    c.config().pins.reset.write(&mut m, false).unwrap();
    m.inject(Inject::Ignore(S::Reset));
    assert_eq!(c.configure(&mut m), Err(Fault::Readback(S::Reset).into()));
    assert_eq!(c.state(), State::New);
    assert!(!m.level(S::Power));
    m.inject(Inject::None);
    c.configure(&mut m).unwrap();
    assert!(m.level(S::Reset));
}
