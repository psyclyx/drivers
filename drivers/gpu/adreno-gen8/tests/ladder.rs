//! Bring-up rung by rung, one submission, and the way down.
#![allow(clippy::many_single_char_names, reason = "a and b are address spaces")]
mod common;
use adreno_gen8::{Error, Fault, Invalid, Outcome, State, Submitted, Wait};
use adreno_gen8_model::{Injection, ModelConfig, SecureExit, Stream};
use common::*;
use hw::time::us;

#[test]
fn from_cold_to_work_and_down() {
    let s = world();
    let mut r = bring_up(&s);
    assert_eq!(r.gpu.state(), State::Running);
    assert_eq!(r.gpu.slices(), 0b111);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    let work = Stream::new()
        .bin(DATA + 4, 2)
        .work(500)
        .store(DATA + 8, 3)
        .draw(DATA, 1);
    let work = r.code(a, CODE, &work);
    let p = r.submit(a, &[work]);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(p, Outcome::Done)]);
    assert_eq!(words(&out, 3), [1, 2, 3]);
    assert_eq!(r.q.is_done(p), Some(true));
    r.down().unwrap();
    r.clean();
}

/// The GMU collapses the core between two submissions. The second write
/// pointer is dropped, and has to be repeated.
#[test]
fn work_after_a_collapse() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    for n in 0..4u32 {
        s.advance(us(1000));
        assert!(!r.core_on(), "idle, and on at {n}");
        let work = r.code(a, CODE, &Stream::new().draw(DATA, n + 1));
        let Submitted { delivered, .. } = r.q.submit(&s, &r.bell, a, &[work]).unwrap();
        assert!(!delivered);
        r.flush().unwrap();
        assert!(r.core_on());
        r.settle().unwrap();
        assert_eq!(words(&out, 1), [n + 1]);
        assert_eq!(r.outcomes().len(), 1);
    }
    r.clean();
}

/// Everything after a failure: out through `abort`, and up again.
fn afterwards(r: &mut Rig<'_>) {
    assert_eq!(r.gpu.state(), State::Unsettled);
    assert_eq!(r.start(), Err(Invalid::State.into()));
    r.gpu.abort(r.s, &mut r.q).unwrap();
    r.suspend();
    r.s.with_device(|m, _| m.repair());
    r.refuse = None;
    r.q.settle(r.s, HANG, None).unwrap();
    r.again(|_, _| true);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    let work = r.code(a, CODE, &Stream::new().draw(DATA, 5));
    r.submit(a, &[work]);
    r.settle().unwrap();
    assert_eq!(words(&out, 1), [5]);
    r.down().unwrap();
    r.clean();
}

/// Each rung fails with its own name, and the way out is the same.
#[test]
fn every_rung_says_what_it_waited_for() {
    use Injection::*;
    for (what, label) in [
        (NoBoot, Wait::GmuBoot),
        (NoQueues, Wait::HfiInit),
        (Mute, Wait::Ack),
        (CoreStuck, Wait::Oob),
        (CpStuck, Wait::Boot),
        (GatingStuck, Wait::Gating),
    ] {
        let s = world();
        let mut r = cold(&s);
        r.inject(what);
        match r.start() {
            Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, label),
            other => panic!("{what:?}: {other:?}"),
        }
        r.clean();
        afterwards(&mut r);
    }
}

#[test]
fn what_the_firmware_says_no_to() {
    use adreno_gen8::Unsupported;
    use adreno_gen8::hfi::id;
    let lies = Fault::CoreOff { status: 3 };
    let refused = |id| {
        Error::from(Fault::Refused {
            id,
            result: 1,
            error: 1,
        })
    };
    for (what, error) in [
        (Injection::CoreLies, lies.into()),
        (
            Injection::ReportError(7),
            Fault::GmuError { code: 7 }.into(),
        ),
        (Injection::Refuse(id::BUS_TABLE), refused(id::BUS_TABLE)),
        (Injection::Refuse(id::FEATURE), refused(id::FEATURE)),
        (Injection::Refuse(id::START), refused(id::START)),
        (
            Injection::Unknown(id::FEATURE),
            Unsupported::Message { id: id::FEATURE }.into(),
        ),
    ] {
        let s = world();
        let mut r = cold(&s);
        r.inject(what);
        assert_eq!(r.start(), Err(error), "{what:?}");
        afterwards(&mut r);
    }
}

#[test]
fn what_the_platform_says_no_to() {
    for (what, fault) in [
        ("memory", Fault::Bandwidth),
        ("aperture", Fault::Aperture),
        ("zap", Fault::Zap),
    ] {
        let s = world();
        let mut r = cold(&s);
        r.refuse = Some(what);
        assert_eq!(r.start(), Err(fault.into()));
        // Between two steps nothing is unsettled, but the way out is one.
        r.gpu.abort(&s, &mut r.q).unwrap();
        r.suspend();
        r.refuse = None;
        r.again(|_, _| true);
        r.down().unwrap();
        r.clean();
    }
    // This one comes before the first register access.
    let s = world();
    let mut r = cold(&s);
    r.refuse = Some("registers");
    assert_eq!(r.start(), Err(Fault::SecureRegisters.into()));
    r.refuse = None;
    r.start().unwrap();
    r.clean();
}

/// Parts and platforms differ.
#[test]
fn other_parts() {
    let canoe = ModelConfig::canoe();
    for cfg in [
        ModelConfig {
            slices: 0b110,
            fuses: 0,
            ..canoe.clone()
        },
        ModelConfig {
            secure_exit: SecureExit::TrustRegister,
            ..canoe.clone()
        },
        ModelConfig {
            protocol: 4,
            averages: false,
            ..canoe.clone()
        },
    ] {
        let s = world_with(cfg.clone());
        let mut r = bring_up(&s);
        assert_eq!(r.gpu.slices(), cfg.slices);
        assert_eq!(r.gpu.votes_averages(), cfg.averages);
        r.clean();
        if cfg.protocol > 4 {
            r.down().unwrap();
            r.clean();
        }
    }
    let s = world_with(ModelConfig { slices: 0, ..canoe });
    let mut r = cold(&s);
    assert_eq!(r.start(), Err(Fault::Slices { mask: 0 }.into()));
}

/// The features go together with what the secure world has set.
#[test]
fn limits_need_the_secure_world() {
    use adreno_gen8::hfi::{FEATURE_BCL, FEATURE_CLX, FEATURE_IFPC};
    for (refuse, on) in [(None, true), (Some("limits"), false)] {
        let s = world();
        let mut r = cold(&s);
        r.refuse = refuse;
        r.start().unwrap();
        let has = |f| s.with_device(|m, _| m.features().iter().any(|(have, _)| *have == f));
        assert_eq!((has(FEATURE_BCL), has(FEATURE_CLX)), (on, on));
        assert!(has(FEATURE_IFPC));
        r.clean();
    }
}

/// Without permission to collapse the core stays on, and slumber turns it
/// off all the same.
#[test]
fn a_core_that_stays_on() {
    let s = world();
    let mut cfg = config();
    cfg.features.collapse = None;
    let mut r = cold_with(&s, &cfg);
    r.start().unwrap();
    r.interrupt();
    s.advance(us(5000));
    assert!(r.core_on());
    r.down().unwrap();
    r.clean();
}

#[test]
fn levels() {
    let s = world();
    let mut r = bring_up(&s);
    let level = || s.with_device(|m, _| m.level());
    assert_eq!(level(), (2, 1, 0));
    let mut set = |core, memory, average| {
        let f = r.gpu.set_level(&s, &mut r.gmu, core, memory, average);
        s.run_within(PATIENCE, f).expect("it ends")
    };
    set(Some(2), None, None).unwrap();
    assert_eq!(level(), (3, 1, 0));
    set(None, Some(3), Some(4000)).unwrap();
    assert_eq!((level().0, level().1), (3, 3));
    assert!(level().2 > 0);
    assert_eq!(set(Some(3), None, None), Err(Invalid::Level(3).into()));
    assert_eq!(set(None, Some(0), None), Err(Invalid::Level(0).into()));
    r.inject(Injection::StaleAnswer);
    let f = r.gpu.set_level(&s, &mut r.gmu, Some(0), None, None);
    s.run_within(PATIENCE, f).unwrap().unwrap();
    assert_eq!(level().0, 1);
    // They work with the core collapsed, too.
    s.advance(us(1000));
    assert!(!r.core_on());
    let f = r.gpu.set_level(&s, &mut r.gmu, Some(1), None, None);
    s.run_within(PATIENCE, f).unwrap().unwrap();
    r.down().unwrap();
    r.clean();
}

/// Up and down several times. The second start wakes the resource
/// controller.
#[test]
fn round_and_round() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let out = r.map(a, DATA);
    for n in 0..4u32 {
        let work = r.code(a, CODE, &Stream::new().draw(DATA + u64::from(n) * 4, n));
        r.submit(a, &[work]);
        r.settle().unwrap();
        r.down().unwrap();
        r.again(|_, _| true);
    }
    assert_eq!(words(&out, 4), [0, 1, 2, 3]);
    assert_eq!(r.outcomes().len(), 4);
    r.clean();
}

/// Each step down that fails has a name too, and `abort` still leads out.
#[test]
fn a_way_down_that_fails() {
    for (what, label) in [
        (Injection::Busy, Wait::Drain),
        (Injection::StaysOn, Wait::LowestIdle),
        (Injection::VotesStuck, Wait::Votes),
        (Injection::RsccStuck, Wait::RsccSleep),
        (Injection::HaltStuck, Wait::ClientHalt),
    ] {
        let s = world();
        let mut r = bring_up(&s);
        r.inject(what);
        match r.down() {
            Err(Error::Timeout { waiting_for, .. }) => assert_eq!(waiting_for, label),
            other => panic!("{what:?}: {other:?}"),
        }
        afterwards(&mut r);
    }
}

#[test]
fn requests_out_of_turn() {
    let s = world();
    let mut r = cold(&s);
    let a = r.space(0x10, 7);
    let asleep = Err(Invalid::Asleep.into());
    let state = Err(Invalid::State.into());
    assert_eq!(r.gpu.busy_ticks(), asleep);
    assert_eq!(r.gpu.progress().map(|_| ()), asleep.map(|_| ()));
    assert_eq!(
        r.q.submit(&s, &r.bell, a, &[]).map(|_| ()),
        Err(Invalid::Asleep.into())
    );
    assert_eq!(
        r.gpu.abort(&s, &mut r.q).map(|_| ()),
        Err(Invalid::Asleep.into())
    );
    assert_eq!(r.gpu.configure(&s), state);
    r.start().unwrap();
    assert_eq!(r.start(), state);
    r.submit(a, &[]);
    assert_eq!(r.down(), Err(Invalid::Busy.into()));
    assert_eq!(r.q.settle(&s, HANG, None), Err(Invalid::State.into()));
    r.settle().unwrap();
    r.down().unwrap();
    r.clean();
}

/// The firmware's log arrives without anyone asking.
#[test]
fn trace() {
    use adreno_gen8::hfi::Incoming;
    let s = world();
    let mut r = bring_up(&s);
    r.inject(Injection::Trace(0x1234));
    let irq = r.irq.take_gmu_irq().unwrap().unwrap();
    assert_eq!(irq.fault(), None);
    let m = r.gmu.trace(&s).unwrap();
    assert!(
        matches!(m, Some(Incoming::Debug { data: 0x1234, .. })),
        "{m:?}"
    );
    assert_eq!(r.gmu.trace(&s), Ok(None));
    assert_eq!(r.irq.take_gmu_irq(), Ok(None));
    r.clean();
}

/// The busy counter counts work and not time.
#[test]
fn busy_time() {
    let s = world();
    let mut r = bring_up(&s);
    let a = r.space(0x10, 7);
    let before = r.gpu.busy_ticks().unwrap();
    let work = r.code(a, CODE, &Stream::new().work(1_000_000));
    r.submit(a, &[work]);
    r.settle().unwrap();
    s.advance(us(3000));
    let spent = r.gpu.busy_ticks().unwrap() - before;
    assert!((19_200..20_000).contains(&spent), "{spent}");
    r.clean();
}
