//! Cancellation and partial provider failures.
mod common;
use common::*;
use hw::{
    Kind,
    time::{ms, us},
};
use s51xx_power::{
    Boot, Config, Error, Fault, Flags, Function, Invalid, Link, Operation as Op, Request as R,
    Reset, Signal as S, State, Wait,
};
use s51xx_power_model::{Fault as Inject, ModelConfig};

#[test]
fn cancellation_keeps_edge_deadlines() {
    for elapsed in 1..40 {
        let (s, mut c, mut m) = world(Flags::NONE);
        let mut provider = m.provider();
        assert_eq!(
            s.run_within(ms(elapsed), c.start(&s, &mut m, &mut provider)),
            None
        );
        assert_eq!(c.operation(), Some(Op::Start));
        assert_eq!(c.pending(), None);
        assert_eq!(
            s.run(c.start(&s, &mut m, &mut provider)),
            Err(Invalid::Busy.into())
        );
        s.run(c.resume(&s, &mut m, &mut provider)).unwrap();
        assert_eq!(s.now().since(hw::Instant::ZERO), ms(40));
        assert_eq!(writes(&m).len(), 13);
        shutdown(&s, &mut c, &mut m);
    }
}
#[test]
fn interrupted_dump_pulse_restores_previous_level() {
    let (s, mut c, mut m) = online(Flags::DUMP_TOGGLE | Flags::DISPLAY);
    apply(&s, &mut c, &mut m, Op::Display(false));
    m.clear();
    let mut provider = m.provider();
    assert_eq!(
        s.run_within(ms(22), c.apply(&s, &mut m, &mut provider, Op::AnnounceDump)),
        None
    );
    assert!(m.level(S::Active));
    s.run(c.resume(&s, &mut m, &mut provider)).unwrap();
    assert!(!m.level(S::Active));
    assert_eq!(
        writes(&m),
        [(S::Dump, true), (S::Active, true), (S::Active, false)]
    );
}
#[test]
fn explicit_provider_reconciliation_never_reissues() {
    let points = [
        R::Access(true),
        R::Root(Some(Link::Rom)),
        R::Function(Function::Attach),
        R::Vectors(true),
    ];
    for accepted in [false, true] {
        for request in points {
            let (s, mut c, mut m) = world(Flags::NONE);
            apply(&s, &mut c, &mut m, Op::Start);
            let peer = m.clone();
            let mut pause = async |r| {
                if r == request {
                    if accepted {
                        peer.request(r)?;
                    }
                    core::future::pending().await
                } else {
                    peer.request(r)
                }
            };
            assert_eq!(
                s.run_within(ms(300), c.apply(&s, &mut m, &mut pause, Op::Rom)),
                None
            );
            assert_eq!(c.pending(), Some(request));
            let mut provider = m.provider();
            assert_eq!(
                s.run(c.resume(&s, &mut m, &mut provider)),
                Err(Invalid::Pending.into())
            );
            assert_eq!(
                s.run(c.stop(&s, &mut m, &mut provider)),
                Err(Invalid::Pending.into())
            );
            assert_eq!(
                c.resolve(R::ClockRestart, false),
                Err(Invalid::Pending.into())
            );
            c.resolve(request, accepted).unwrap();
            s.run(c.resume(&s, &mut m, &mut provider)).unwrap();
            assert_eq!(requests(&m), points);
            shutdown(&s, &mut c, &mut m);
        }
    }
}
#[test]
fn unwind_each_rejected_request() {
    for request in [
        R::Access(true),
        R::Root(Some(Link::Rom)),
        R::Function(Function::Attach),
        R::Vectors(true),
    ] {
        let (s, mut c, mut m) = world(Flags::NONE);
        apply(&s, &mut c, &mut m, Op::Start);
        m.inject(Inject::Reject(request));
        let mut provider = m.provider();
        assert_eq!(
            s.run(c.apply(&s, &mut m, &mut provider, Op::Rom)),
            Err(Fault::Provider(request, Kind::Device).into())
        );
        assert_eq!(c.pending(), None);
        assert_eq!(c.state(), State::Transition);
        shutdown(&s, &mut c, &mut m);
    }
}
#[test]
fn stop_resumes_at_first_failed_release() {
    for request in [
        R::Vectors(false),
        R::Function(Function::Suspend),
        R::Root(None),
        R::Function(Function::Detach),
        R::Access(false),
    ] {
        let (s, mut c, mut m) = online(Flags::NONE);
        m.clear();
        m.inject(Inject::Reject(request));
        let mut provider = m.provider();
        assert_eq!(
            s.run(c.stop(&s, &mut m, &mut provider)),
            Err(Fault::Provider(request, Kind::Device).into())
        );
        m.inject(Inject::None);
        shutdown(&s, &mut c, &mut m);
        assert_eq!(
            requests(&m),
            [
                R::Vectors(false),
                R::Function(Function::Suspend),
                R::Root(None),
                R::Function(Function::Detach),
                R::Access(false)
            ]
        );
    }
}
#[test]
fn boot_wait_retains_its_deadline() {
    let cfg = ModelConfig {
        boot: None,
        ..Default::default()
    };
    let (s, mut c, mut m) = world_with(cfg, &Config::new(cfg.pins()));
    for op in [Op::Start, Op::Rom] {
        apply(&s, &mut c, &mut m, op);
    }
    let mut provider = m.provider();
    let start = s.now();
    assert_eq!(
        s.run_within(
            ms(2010),
            c.apply(&s, &mut m, &mut provider, Op::Boot(Boot::Normal))
        ),
        None
    );
    let result = s
        .run_within(ms(2050), c.resume(&s, &mut m, &mut provider))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Wake,
            ..
        })
    ));
    assert_eq!(s.now().since(start), ms(4030));
    m.signal(S::PeerWake, true);
    s.run(c.resume(&s, &mut m, &mut provider)).unwrap();
    assert_eq!(c.state(), State::Booting);
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn pending_clock_and_pmic_have_distinct_recovery() {
    let (s, mut c, mut m) = online(Flags::DCXO | Flags::PMIC);
    let mut provider = m.provider();
    let mut pause = async |r| {
        if matches!(r, R::ClockRestart | R::PmicReset) {
            core::future::pending().await
        } else {
            provider(r).await
        }
    };
    let op = Op::Reset(Reset::Dump {
        silent: false,
        cold: true,
    });
    assert_eq!(
        s.run_within(ms(100), c.apply(&s, &mut m, &mut pause, op)),
        None
    );
    assert_eq!(c.pending(), Some(R::ClockRestart));
    m.request(R::ClockRestart).unwrap();
    c.resolve(R::ClockRestart, true).unwrap();
    assert_eq!(
        s.run_within(ms(120), c.resume(&s, &mut m, &mut pause)),
        None
    );
    assert_eq!(c.pending(), Some(R::PmicReset));
    c.resolve(R::PmicReset, false).unwrap();
    s.run_within(us(100), c.resume(&s, &mut m, &mut provider))
        .unwrap()
        .unwrap();
    assert_eq!(c.state(), State::Powered);
}
