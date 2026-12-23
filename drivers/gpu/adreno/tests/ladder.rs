//! Each rung of the ladder, and what each says when it breaks.
mod common;
use adreno::regs::{self, RBBM_CLOCK_CNTL_TP0, UCHE_CACHE_WAYS};
use adreno::{Error, Fault, Invalid, Outcome, SecureExit, StallsTerminated, State, Wait};
use adreno_model::{Injection, ModelConfig, SecureExit as Exit, Stream, Violation};
use common::*;
use hw::time::us;

fn timed_out(e: Error, on: Wait) -> bool {
    matches!(e, Error::Timeout { waiting_for, .. } if waiting_for == on)
}

#[test]
fn a_user_stream_runs_and_signals() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let out = r.map(&mut a, DATA, &[]);
    let job = r.code(&mut a, CODE, &Stream::new().shade(DATA, 16, 0xabcd));
    let p = r.submit(a.table(), &[job]);
    r.settle().unwrap();
    assert_eq!(r.outcomes(), [(p, Outcome::Done)]);
    assert_eq!(words(&out, 17)[15..], [0xabcd, 0]);
    // The switch leaves the caller's tag where a fault will report it.
    let switches = s.with_device(|m, _| m.mmu.switches.clone());
    assert_eq!(switches, [(0, a.table().ttbr0, 7)]);
    r.clean();
}

/// Step by step, with what can be seen after each.
#[test]
fn rungs_in_order() {
    let s = world();
    let mut r = cold(&s);
    let kernel = r.kernel.table();
    let early = s.run(r.gpu.power_on(&s)).unwrap_err();
    assert_eq!(early, Invalid::State.into());
    s.run(r.gpu.identify(&s)).unwrap();
    assert_eq!(r.gpu.state(), State::Identified);
    s.run(r.gpu.power_on(&s)).unwrap();
    assert_eq!(r.gpu.state(), State::Powered);
    r.gpu.configure(&s).unwrap();
    assert_eq!(r.gpu.state(), State::Configured);
    let mut odd = Vec::new();
    r.gpu.mismatches(|w, v| odd.push((w, v))).unwrap();
    assert_eq!(odd, []);
    s.with_device(|m, _| m.set_aperture(true));
    s.run(r.gpu.boot(&s, &mut r.q, kernel)).unwrap();
    assert_eq!(r.gpu.state(), State::Booted);
    s.with_device(adreno_model::Model::load_zap);
    s.run(r.gpu.leave_secure(&s, &mut r.q, SecureExit::ZapLoaded))
        .unwrap();
    assert_eq!(r.gpu.state(), State::Open);
    let refused = r.q.submit(&s, &r.bell, kernel, &[]).unwrap_err();
    assert_eq!(refused, Invalid::Asleep.into());
    assert!(!s.irq_asserted());
    s.run(r.gpu.first_fence(&s, &mut r.q)).unwrap();
    assert_eq!(r.gpu.state(), State::Running);
    assert!(s.irq_asserted(), "the fence raised no interrupt");
    r.interrupt();
    assert!(!s.irq_asserted());
    r.clean();
}

#[test]
fn identify_fails_without_power_or_clock() {
    let s = world();
    let mut r = cold(&s);
    s.with_device(adreno_model::Model::power_down);
    let e = r.start().unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::Counter { ticks: 0, .. })),
        "{e}"
    );
    assert_eq!(r.gpu.state(), State::Unsettled);
}

/// The low half wraps between two samples, and between two halves.
#[test]
fn counters_are_read_whole() {
    // Each start puts the wrap somewhere else in the sequence of reads.
    for start in 0..16 {
        let s = world_with(ModelConfig {
            counter_base: 0x7_ffff_0000 + start * 0x55,
            ..ModelConfig::holi()
        });
        let r = bring_up(&s);
        r.inject(Injection::CounterStep(0x100));
        let mut last = r.gpu.sample().unwrap().total;
        assert!(last < 8 << 32, "wrapped too early to tell");
        for _ in 0..100 {
            s.advance(us(7));
            let now = r.gpu.sample().unwrap().total;
            assert!(now > last && now - last < 0x4000, "{last:#x} then {now:#x}");
            last = now;
        }
        assert!(last > 8 << 32);
        r.clean();
    }
}

#[test]
fn each_rung_names_itself() {
    let run = |what: Injection| {
        let s = world();
        let mut r = cold(&s);
        r.inject(what);
        let e = r.start().unwrap_err();
        (e, r.gpu.state())
    };
    for (what, label) in [
        (Injection::SptpracStuck, Wait::ShaderOn),
        (Injection::MicrocodeDead, Wait::Boot),
        (Injection::ShadowLost, Wait::Boot),
    ] {
        let (e, state) = run(what);
        assert!(timed_out(e, label), "{e}");
        assert_eq!(state, State::Unsettled);
    }
}

/// The command processor's own error ends the wait at once.
#[test]
fn a_reported_error_ends_the_boot() {
    let s = world();
    let mut r = cold(&s);
    s.run(r.gpu.identify(&s)).unwrap();
    s.run(r.gpu.power_on(&s)).unwrap();
    r.gpu.configure(&s).unwrap();
    r.inject(Injection::MicrocodeDead);
    let kernel = r.kernel.table();
    let before = s.now();
    let boot = r.gpu.boot(&s, &mut r.q, kernel);
    let both = s.run(async {
        let mut boot = std::pin::pin!(boot);
        let mut n = 0;
        core::future::poll_fn(|cx| {
            n += 1;
            if n == 5 {
                s.with_device(|m, _| m.inject(Injection::RaiseCp(1)));
            }
            boot.as_mut().poll(cx)
        })
        .await
    });
    assert_eq!(both, Err(Fault::Microcode { status: 1 }.into()));
    assert!(s.now().since(before) < us(200));
}

#[test]
fn the_secure_world_may_refuse() {
    for (what, fault) in [("aperture", Fault::Aperture), ("zap", Fault::Zap)] {
        let s = world();
        let mut r = cold(&s);
        let mut world = Firmware {
            s: &s,
            refuse: Some(what),
        };
        let kernel = r.kernel.table();
        let e = s.run(r.gpu.start(&s, &mut r.q, kernel, &mut world));
        assert_eq!(e, Err(fault.into()));
        // The way out of a failed start is the same as out of a hang.
        r.gpu.abort(&s, &mut r.q).unwrap();
        r.down();
        power_up(&s, kernel);
        r.start().unwrap();
        r.clean();
    }
}

#[test]
fn a_board_without_a_zap_image() {
    let s = world_with(ModelConfig {
        secure_exit: Exit::TrustRegister,
        ..ModelConfig::holi()
    });
    let mut r = bring_up(&s);
    r.submit(r.kernel.table(), &[]);
    r.settle().unwrap();
    r.clean();
}

/// Registers that drop bits nobody depends on change nothing but the
/// report.
#[test]
fn unimplemented_bits_are_tolerated() {
    let s = world_with(ModelConfig {
        unimplemented: vec![
            (UCHE_CACHE_WAYS.offset, 4),
            (RBBM_CLOCK_CNTL_TP0.offset, 0xffff_0000),
            (regs::RBBM_CLOCK_CNTL.offset, 0x82),
            (regs::GBIF_HALT.offset, !3),
            (regs::RBBM_INT_0_MASK.offset, 1 << 28),
        ],
        ..ModelConfig::holi()
    });
    let mut r = bring_up(&s);
    let mut odd = Vec::new();
    r.gpu.mismatches(|w, v| odd.push((w.offset, v))).unwrap();
    assert_eq!(
        odd,
        [
            (UCHE_CACHE_WAYS.offset, 0),
            (RBBM_CLOCK_CNTL_TP0.offset, 0x2222)
        ]
    );
    r.submit(r.kernel.table(), &[]);
    r.settle().unwrap();
    r.clean();
}

#[test]
fn down_and_up_again() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let out = r.map(&mut a, DATA, &[]);
    for round in 1..4 {
        let job = Stream::new().shade(DATA, 4, round);
        let va = CODE + u64::from(round) * 0x1000;
        let job = r.code(&mut a, va, &job);
        r.submit(a.table(), &[job]);
        let busy = s.run(r.gpu.stop(&s, &mut r.q)).unwrap_err();
        assert_eq!(busy, Invalid::Busy.into());
        r.settle().unwrap();
        assert_eq!(words(&out, 1), [round]);
        s.run(r.gpu.stop(&s, &mut r.q)).unwrap();
        r.down();
        assert_eq!(r.gpu.sample(), Err(Invalid::Asleep.into()));
        power_up(&s, r.kernel.table());
        r.start().unwrap();
        r.interrupt();
    }
    r.clean();
}

/// A halt that is never acknowledged is an error on the way to sleep, and
/// only a note on the way through a reset.
#[test]
fn a_stuck_halt() {
    let s = world();
    let mut r = bring_up(&s);
    r.interrupt();
    s.run(r.gpu.stop(&s, &mut r.q)).unwrap();
    r.inject(Injection::HaltStuck);
    let e = s.run(r.gpu.halt(&s, StallsTerminated)).unwrap_err();
    assert!(timed_out(e, Wait::GxHalt), "{e}");
    r.gpu.abort(&s, &mut r.q).unwrap();
    let retain = s.run(r.gpu.halt(&s, StallsTerminated)).unwrap();
    s.run(r.gpu.power_off(&s, retain)).unwrap();
    let ignored = s.events().iter().filter(|e| e.contains("gnored")).count();
    assert_eq!(ignored, 3, "{:?}", s.events());
}

#[test]
fn an_idle_gpu_is_not_busy() {
    let s = world();
    let mut r = bring_up(&s);
    let mut a = space(&s, &r.q, 0x10, 7);
    let spin = r.code(&mut a, CODE, &Stream::new().spin(CODE));
    let load = |r: &Rig<'_>| {
        let before = r.gpu.sample().unwrap();
        s.advance(us(500));
        r.gpu.sample().unwrap().load_since(before).unwrap()
    };
    s.advance(us(100));
    assert!(load(&r) < 10);
    r.submit(a.table(), &[spin]);
    s.advance(us(100));
    assert!(load(&r) > 990);
}

/// What a caller must do itself is noticed if it does not: here the
/// aperture call that only claims to have worked.
#[test]
fn a_closed_aperture_hangs_the_first_switch() {
    let s = world();
    let mut r = bring_up(&s);
    s.with_device(|m, _| m.set_aperture(false));
    let a = space(&s, &r.q, 0x10, 7);
    let p = r.submit(a.table(), &[]);
    assert_eq!(r.settle(), Err(p.seqno));
    let seen = s.with_device(|m, _| m.take_violations());
    assert_eq!(seen, [Violation::ApertureClosed]);
    r.recover(HANG, None, |_, _| true);
    assert_eq!(r.outcomes(), [(p, Outcome::Failed(HANG))]);
    r.submit(a.table(), &[]);
    r.settle().unwrap();
    r.clean();
}

/// A step out of turn is refused and changes nothing.
#[test]
fn steps_out_of_turn() {
    let s = world();
    let mut r = bring_up(&s);
    let refused = Err(adreno::Invalid::State.into());
    assert_eq!(r.start(), refused);
    assert_eq!(s.run(r.gpu.power_on(&s)), refused);
    assert_eq!(r.gpu.configure(&s), refused);
    let kernel = r.kernel.table();
    assert_eq!(s.run(r.gpu.boot(&s, &mut r.q, kernel)), refused);
    let halt = s.run(r.gpu.halt(&s, StallsTerminated));
    assert_eq!(halt.map(drop), refused);
    assert_eq!(r.gpu.state(), State::Running);
    r.submit(kernel, &[]);
    // Not while something is outstanding either.
    let busy = Err(adreno::Invalid::Busy.into());
    assert_eq!(s.run(r.gpu.stop(&s, &mut r.q)), busy);
    r.settle().unwrap();
    r.clean();
}
