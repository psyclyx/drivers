//! Interrupt polarity, power transitions and link failure.
mod common;
use common::*;
use gpio::Trigger;
use hw::{Kind, time::ms};
use s51xx_power::{
    Boot, Error, Event, Fault, Flags as F, Function as Fn, Invalid, Link, Operation as Op,
    Request as R, Reset, Signal as S, Source, Speed, State, Unsupported, Work,
};
use s51xx_power_model::Fault as Inject;

fn sample(s: &Clock, c: &mut Host, m: &Peer, source: Source, on: bool) -> Event {
    let h = c.irq_handle(source).unwrap();
    m.signal(source.signal(), on);
    let irq = h.take_irq(m).unwrap();
    assert_eq!(irq.source(), source);
    assert_eq!(irq.level(), on);
    let result = c.on_irq(s, irq).unwrap();
    assert_eq!(c.on_irq(s, irq), Err(Invalid::Stale.into()));
    result
}
#[test]
fn sleep_rechecks_and_arms_the_opposite_level() {
    let (s, mut c, mut m) = online(F::ADAPTIVE);
    let route = c.irq_handle(Source::Wake).unwrap();
    assert_eq!(route.trigger(), Trigger::Low);
    assert_eq!(route.pin(), S::PeerWake);
    assert!(route.wake());
    assert_eq!(
        sample(&s, &mut c, &m, Source::Wake, false),
        Event::Link(Work::Sleep)
    );
    assert_eq!(c.irq_handle(Source::Wake).unwrap().trigger(), Trigger::High);
    let mut provider = m.provider();
    assert_eq!(s.run(c.idle(&s, &mut m, &mut provider, || true)), Ok(false));
    m.schedule(S::PeerWake, ms(20));
    assert_eq!(
        s.run(c.idle(&s, &mut m, &mut provider, || false)),
        Ok(false)
    );
    assert_eq!(c.state(), State::Online);
    assert_eq!(c.work(), None);
    m.clear();
    idle(&s, &mut c, &mut m);
    assert_eq!(
        requests(&m),
        [R::Vectors(false), R::Function(Fn::Suspend), R::Root(None)]
    );
    assert!(!c.blocks_suspend());
    m.clear();
    assert!(c.request_wake(&mut m).unwrap());
    assert!(!c.request_wake(&mut m).unwrap());
    apply(&s, &mut c, &mut m, Op::Wake);
    assert_eq!(
        requests(&m),
        [
            R::Root(Some(Link::Runtime(Speed::Minimum))),
            R::Function(Fn::RestoreRuntime),
            R::L1(true),
            R::Vectors(true),
            R::LinkAck
        ]
    );
    assert!(c.blocks_suspend());
    assert_eq!(c.work(), None);
    m.clear();
    apply(&s, &mut c, &mut m, Op::Speed(Speed::Minimum));
    assert_eq!(requests(&m), []);
    apply(&s, &mut c, &mut m, Op::Speed(Speed::Maximum));
    assert_eq!(requests(&m), [R::Speed(Speed::Maximum)]);
    idle(&s, &mut c, &mut m);
    assert!(requests(&m).contains(&R::L1(false)));
    assert_eq!(
        sample(&s, &mut c, &m, Source::Wake, true),
        Event::Link(Work::Wake)
    );
    apply(&s, &mut c, &mut m, Op::Wake);
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn system_resume_resamples_deferred_wake() {
    for high in [false, true] {
        let (s, mut c, mut m) = online(F::NONE);
        let mut provider = m.provider();
        assert_eq!(
            s.run(c.apply(&s, &mut m, &mut provider, Op::Suspend)),
            Err(Invalid::Busy.into())
        );
        idle(&s, &mut c, &mut m);
        m.clear();
        apply(&s, &mut c, &mut m, Op::Suspend);
        assert!(c.suspended());
        assert!(!m.level(S::Active));
        assert_eq!(sample(&s, &mut c, &m, Source::Wake, true), Event::Deferred);
        assert!(c.irq_handle(Source::Wake).is_none());
        assert_eq!(c.work(), None);
        assert_eq!(c.request_wake(&mut m), Err(Invalid::State.into()));
        m.signal(S::PeerWake, high);
        apply(&s, &mut c, &mut m, Op::SystemResume);
        assert_eq!(requests(&m), [R::Time, R::RestoreAccess, R::Time]);
        assert_eq!(c.work(), high.then_some(Work::Wake));
        assert!(!c.suspended());
        assert!(m.level(S::Active));
        assert_eq!(
            c.irq_handle(Source::Wake).unwrap().trigger(),
            if high { Trigger::Low } else { Trigger::High }
        );
        shutdown(&s, &mut c, &mut m);
    }
}
#[test]
fn panel_owns_ap_active() {
    let (s, mut c, mut m) = online(F::DISPLAY);
    idle(&s, &mut c, &mut m);
    m.clear();
    apply(&s, &mut c, &mut m, Op::Display(false));
    apply(&s, &mut c, &mut m, Op::Suspend);
    apply(&s, &mut c, &mut m, Op::SystemResume);
    assert!(!m.level(S::Active));
    assert_eq!(requests(&m), [R::Time, R::RestoreAccess]);
    apply(&s, &mut c, &mut m, Op::Display(true));
    assert_eq!(writes(&m), [(S::Active, false), (S::Active, true)]);
}
#[test]
fn voice_call_and_warm_reset_hold() {
    let (s, mut c, mut m) = online(F::VOICE | F::WATCH_WARM);
    assert!(c.irq_handle(Source::Warm).is_none());
    c.voice(&m, true).unwrap();
    assert!(!c.blocks_suspend());
    assert_eq!(c.irq_handle(Source::Warm).unwrap().trigger(), Trigger::Low);
    assert_eq!(
        sample(&s, &mut c, &m, Source::Warm, true),
        Event::Hold(true)
    );
    assert_eq!(c.irq_handle(Source::Warm).unwrap().trigger(), Trigger::High);
    assert!(c.blocks_suspend());
    assert_eq!(
        s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::Suspend)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(
        sample(&s, &mut c, &m, Source::Warm, false),
        Event::Hold(false)
    );
    apply(&s, &mut c, &mut m, Op::Suspend);
    assert_eq!(c.voice(&m, false), Err(Invalid::State.into()));
    apply(&s, &mut c, &mut m, Op::SystemResume);
    let stale = c.irq_handle(Source::Warm).unwrap().take_irq(&m).unwrap();
    c.voice(&m, false).unwrap();
    assert_eq!(c.on_irq(&s, stale), Err(Invalid::Stale.into()));
    assert!(c.irq_handle(Source::Warm).is_none());
    assert!(c.blocks_suspend());
}
#[test]
fn active_loss_enters_crash_once() {
    let (s, mut c, mut m) = online(F::ACTIVE_NO_WAKE);
    assert_eq!(c.voice(&m, true), Err(Unsupported::Policy.into()));
    let active = c.irq_handle(Source::Active).unwrap();
    assert_eq!(active.trigger(), Trigger::Low);
    assert!(!active.wake());
    assert_eq!(
        sample(&s, &mut c, &m, Source::Active, true),
        Event::Unchanged
    );
    assert_eq!(sample(&s, &mut c, &m, Source::Active, false), Event::Crash);
    assert!(c.irq_handle(Source::Wake).is_none());
    assert_eq!(c.state(), State::Crashed);
    apply(
        &s,
        &mut c,
        &mut m,
        Op::Reset(Reset::Dump {
            silent: true,
            cold: false,
        }),
    );
    assert!(!m.level(S::Dump));
    apply(&s, &mut c, &mut m, Op::Rom);
    apply(&s, &mut c, &mut m, Op::Boot(Boot::Dump));
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn link_failure_uses_containment() {
    let (s, mut c, mut m) = online(F::ADAPTIVE);
    idle(&s, &mut c, &mut m);
    m.signal(S::PeerWake, true);
    apply(&s, &mut c, &mut m, Op::Wake);
    m.clear();
    c.lost(&s).unwrap();
    assert_eq!(c.state(), State::Lost);
    assert!(c.irq_handle(Source::Active).is_none());
    apply(&s, &mut c, &mut m, Op::Recover);
    assert_eq!(
        requests(&m),
        [
            R::Vectors(false),
            R::Function(Fn::Contain),
            R::Root(None),
            R::Root(Some(Link::Runtime(Speed::Minimum))),
            R::Function(Fn::RestoreRuntime),
            R::L1(true),
            R::Vectors(true),
            R::LinkAck
        ]
    );
    assert_eq!(c.state(), State::Online);
    shutdown(&s, &mut c, &mut m);
}
#[test]
fn runtime_link_power_survives_sleep_recovery_and_interruption() {
    for boundary in [1, 2] {
        let (s, mut c, mut m) = online(F::NONE);
        assert!(c.l1_allowed());
        apply(&s, &mut c, &mut m, Op::L1(true));
        assert!(c.resources().l1);
        m.clear();
        let peer = m.clone();
        let mut cut = sim::Interruption::new(boundary);
        let mut p = async |req| cut.around(|| peer.request(req)).await;
        assert_eq!(
            s.run_within(ms(1), c.apply(&s, &mut m, &mut p, Op::L1(false))),
            None
        );
        assert_eq!(c.pending(), Some(R::L1(false)));
        c.resolve(R::L1(false), boundary == 2).unwrap();
        s.run(c.resume(&s, &mut m, &mut peer.provider())).unwrap();
        assert!(!c.l1_allowed());
        assert!(!c.resources().l1);
        assert_eq!(requests(&m), [R::L1(false)]);
        idle(&s, &mut c, &mut m);
        m.signal(S::PeerWake, true);
        apply(&s, &mut c, &mut m, Op::Wake);
        assert!(!c.resources().l1);
        c.lost(&s).unwrap();
        apply(&s, &mut c, &mut m, Op::Recover);
        assert!(!c.resources().l1);
        idle(&s, &mut c, &mut m);
        m.clear();
        apply(&s, &mut c, &mut m, Op::L1(true));
        assert_eq!(requests(&m), []);
        assert!(c.l1_allowed());
        m.signal(S::PeerWake, true);
        apply(&s, &mut c, &mut m, Op::Wake);
        assert!(c.resources().l1);
        shutdown(&s, &mut c, &mut m);
    }
}

#[test]
fn permanent_l1_inhibit_has_no_enable_path() {
    let (s, mut c, mut m) = online(F::NO_L1);
    assert!(!c.l1_allowed());
    let mut p = m.provider();
    assert_eq!(
        s.run(c.apply(&s, &mut m, &mut p, Op::L1(true))),
        Err(Unsupported::Policy.into())
    );
    idle(&s, &mut c, &mut m);
    m.signal(S::PeerWake, true);
    apply(&s, &mut c, &mut m, Op::Wake);
    assert!(!c.resources().l1);
    assert!(!requests(&m).contains(&R::L1(true)));
    shutdown(&s, &mut c, &mut m);
}

#[test]
fn source_fault_and_removal_are_typed() {
    let (_, c, m) = online(F::NONE);
    let route = c.irq_handle(Source::Wake).unwrap();
    m.inject(Inject::Read(S::PeerWake));
    assert_eq!(
        route.take_irq(&m),
        Err(Fault::Pin(S::PeerWake, Kind::Device).into())
    );
    m.vanish();
    assert_eq!(route.take_irq(&m), Err(Error::Gone));
}

#[test]
fn wake_readback_and_hold_cover_a_reserved_doorbell() {
    let (s, mut c, mut m) = online(F::VOICE);
    idle(&s, &mut c, &mut m);
    c.voice(&m, true).unwrap();
    assert!(!c.blocks_suspend());
    let stale = c.irq_handle(Source::Wake).unwrap().take_irq(&m).unwrap();
    m.inject(Inject::Ignore(S::Wake));
    assert_eq!(c.request_wake(&mut m), Err(Fault::Readback(S::Wake).into()));
    assert_eq!(c.on_irq(&s, stale), Err(Invalid::Stale.into()));
    assert!(c.blocks_suspend());
    assert!(!m.level(S::Wake));
    assert_eq!(
        s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::Suspend)),
        Err(Invalid::Busy.into())
    );
    m.inject(Inject::None);
    assert!(c.request_wake(&mut m).unwrap());
    assert!(!c.request_wake(&mut m).unwrap());
    assert!(c.blocks_suspend());
    apply(&s, &mut c, &mut m, Op::Wake);
    assert!(!c.blocks_suspend());
    shutdown(&s, &mut c, &mut m);
}

#[test]
fn synchronous_sampling_retires_older_snapshots_even_on_a_declined_transition() {
    let (s, mut c, mut m) = online(F::VOICE | F::WATCH_WARM);
    let old = c.irq_handle(Source::Wake).unwrap().take_irq(&m).unwrap();
    m.signal(S::PeerWake, false);
    assert!(
        !s.run(c.idle(&s, &mut m.clone(), &mut m.provider(), || true))
            .unwrap()
    );
    assert_eq!(c.on_irq(&s, old), Err(Invalid::Stale.into()));
    assert_eq!(c.work(), Some(Work::Sleep));
    c.voice(&m, true).unwrap();
    let warm = c.irq_handle(Source::Warm).unwrap().take_irq(&m).unwrap();
    m.signal(S::WarmAck, true);
    assert_eq!(
        s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::Suspend)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(c.on_irq(&s, warm), Err(Invalid::Stale.into()));
    assert!(c.blocks_suspend());
    m.signal(S::WarmAck, false);
    apply(&s, &mut c, &mut m, Op::Suspend);
    m.signal(S::WarmAck, true);
    apply(&s, &mut c, &mut m, Op::SystemResume);
    assert!(c.blocks_suspend());
    assert_eq!(c.irq_handle(Source::Warm).unwrap().trigger(), Trigger::High);
    shutdown(&s, &mut c, &mut m);
}

#[test]
fn active_drop_survives_level_recovery_and_cannot_cross_epochs() {
    let (s, mut c, mut m) = online(F::NONE);
    let active = c.irq_handle(Source::Active).unwrap();
    let high = active.capture(&m, false).unwrap();
    let crash = active.capture(&m, true).unwrap();
    assert!(high.level());
    assert!(!crash.level());
    assert_eq!(c.on_irq(&s, crash), Ok(Event::Crash));
    assert_eq!(c.on_irq(&s, high), Err(Invalid::Stale.into()));
    assert_eq!(c.state(), State::Crashed);
    shutdown(&s, &mut c, &mut m);
}

#[test]
fn masked_crash_blocks_runtime_suspend_and_recovery_is_explicit() {
    let (s, mut c, mut m) = online(F::NONE);
    m.signal(S::PeerActive, false);
    m.signal(S::PeerWake, false);
    assert_eq!(
        s.run(c.idle(&s, &mut m.clone(), &mut m.provider(), || false)),
        Err(Fault::Crash.into())
    );
    assert_eq!(c.state(), State::Crashed);
    assert_eq!(c.operation(), None);
    shutdown(&s, &mut c, &mut m);

    let (s, mut c, mut m) = online(F::NONE);
    idle(&s, &mut c, &mut m);
    apply(&s, &mut c, &mut m, Op::Suspend);
    m.signal(S::PeerActive, false);
    assert_eq!(
        s.run(c.apply(&s, &mut m.clone(), &mut m.provider(), Op::SystemResume)),
        Err(Fault::Crash.into())
    );
    assert_eq!(c.operation(), None);
    assert_eq!(c.state(), State::Crashed);
    assert!(c.blocks_suspend());
    assert_eq!(c.request_wake(&mut m), Err(Invalid::State.into()));
    shutdown(&s, &mut c, &mut m);
}
