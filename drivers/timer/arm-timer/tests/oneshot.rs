//! The clock-event path against the model: attach reads only, a one-shot
//! fires at the right virtual time, the handler masks it, re-arming works,
//! `CVAL` is written before `CTL`, and the control-path wait primitives
//! compose with the timer.

// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
mod common;

use arm_timer::regs::{Cntkctl, Ctl, frame};
use arm_timer::{Config, Error, Invalid, SysReg, Timer};
use arm_timer_model::ModelConfig;
use common::*;
use core::time::Duration;
use hw::wait::wait_for;
use sim::Access;

#[test]
fn attach_reads_only() {
    let (sim, timer) = world(ModelConfig::default());
    let trace = sim.trace();
    assert!(
        trace.iter().all(|a| matches!(a, Access::Read { .. })),
        "ArchTimer::new wrote: {trace:?}"
    );
    assert_eq!(timer.rate(), 62_500_000);
    assert_eq!(timer.counter_width(), 57);
    assert_eq!(timer.max_delta(), (1 << 57) - 1);
    assert_eq!(timer.timer(), Timer::Virt);
    assert!(!timer.rate_is_low());
    assert!(!timer.has_unstable_counter());
    assert!(!timer.is_enabled());
    assert_eq!(timer.counter(), 0x1_0000 - 0x100);
    assert_eq!(timer.now_ns(), 0x1_0000u64.saturating_sub(0x100) * 16);
    assert_eq!(timer.ticks_for_ns(16), 1);
    assert_eq!(timer.ns_for_ticks(62_500_000), 1_000_000_000);
}

#[test]
fn oneshot_fires_on_time_and_handler_masks() {
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    sim.clear_trace();
    let t0 = sim.now();
    timer.set_next_event_ns(1_000_000).unwrap();
    // CVAL before CTL, as set_next_event does.
    let trace = sim.trace();
    let cval = find_write(&trace, frame::CNTV_CVAL.offset, |_| true).unwrap();
    let ctl = find_write(&trace, frame::CNTV_CTL.offset, |v| v == 1).unwrap();
    assert!(cval < ctl, "CVAL must be programmed before enabling");
    assert_eq!(
        count_writes(&trace, frame::CNTP_CTL.offset),
        0,
        "physical timer untouched"
    );
    assert!(timer.is_enabled());
    sim.advance(us(500));
    assert!(!sim.irq_asserted());
    assert!(!timer.is_pending());
    assert!(!timer.handle_irq(), "not ours yet");
    sim.advance(us(500));
    assert!(sim.irq_asserted());
    assert_eq!(sim.asserted_vectors(), vec![1]);
    assert!(timer.is_pending());
    assert!(timer.handle_irq());
    assert!(!sim.irq_asserted(), "IMASK drops the level output");
    assert!(timer.regs().ctl(Timer::Virt).is_set(Ctl::IMASK));
    assert!(
        timer.is_pending(),
        "ISTATUS stays until re-armed or disabled"
    );
    assert_eq!(sim.now().since(t0), Duration::from_millis(1));
    // Re-arm clears the mask.
    timer.set_next_event(62_500).unwrap();
    assert!(!timer.regs().ctl(Timer::Virt).is_set(Ctl::IMASK));
    assert!(!sim.irq_asserted());
    sim.advance(ms(1));
    assert!(sim.irq_asserted());
    timer.shutdown();
    assert!(!timer.is_enabled());
    assert!(!sim.irq_asserted());
    assert_eq!(sim.with_device(|m, _| m.fired()), [0, 2]);
}

#[test]
fn wait_for_composes_with_the_timer() {
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    timer.set_next_event_ns(3_000_000).unwrap();
    let t0 = sim.now();
    let r = sim.run(wait_for(&sim, ms(10), us(100), || {
        timer.is_pending().then_some(())
    }));
    assert!(r.is_ok());
    let dt = sim.now().since(t0);
    assert!(dt >= ms(3) && dt < ms(4), "{dt:?}");
    assert!(timer.handle_irq());
}

#[test]
fn deadline_and_delta_limits() {
    let (sim, timer) = world(ModelConfig::default());
    bring_up(&timer);
    let now = timer.counter();
    timer.set_deadline(now + 625).unwrap();
    sim.advance(us(9));
    assert!(!sim.irq_asserted());
    sim.advance(us(1));
    assert!(sim.irq_asserted());
    let too_far = timer.max_delta() + 1;
    assert_eq!(
        timer.set_next_event(too_far),
        Err(Error::Invalid(Invalid::DeltaTooLarge {
            delta: too_far,
            max: timer.max_delta()
        }))
    );
    // A deadline in the past wraps to a huge delta and is refused.
    assert!(matches!(
        timer.set_deadline(timer.counter() - 1),
        Err(Error::Invalid(Invalid::DeltaTooLarge { .. }))
    ));
    assert!(timer.set_next_event(timer.max_delta()).is_ok());
}

#[test]
fn user_access_and_evtstream_program_cntel0acr() {
    let (sim, timer) = world(ModelConfig::default());
    timer.regs().set_cntkctl(Cntkctl(0x3_03ff));
    timer.set_user_access();
    let k = timer.regs().cntkctl();
    assert!(k.is_set(Cntkctl::EL0VCTEN));
    assert!(
        !k.is_set(Cntkctl::EL0PCTEN) && !k.is_set(Cntkctl::EL0VTEN) && !k.is_set(Cntkctl::EL0PTEN)
    );
    assert!(!k.is_set(Cntkctl::EVNTEN));
    let d = timer.configure_evtstream();
    assert_eq!(d, 12, "62.5 MHz: one event per ~131 us");
    let k = timer.regs().cntkctl();
    assert!(k.is_set(Cntkctl::EVNTEN));
    assert_eq!(k.get(Cntkctl::EVNTI), 12);
    assert_eq!(count_writes(&sim.trace(), frame::CNTEL0ACR.offset), 3);
}

#[test]
fn physical_timer_variant_and_broken_cval() {
    let cfg = Config {
        midr: Some((0x50 << 24) | 0x1),
        ..Config::for_cpu(Timer::Phys, None)
    };
    let (sim, timer) = world_with(ModelConfig::default(), cfg);
    assert_eq!(timer.max_delta(), 0x7fff_ffff, "X-Gene: 31-bit TVAL");
    timer.set_next_event_ns(1_000_000).unwrap();
    assert_eq!(count_writes(&sim.trace(), frame::CNTV_CTL.offset), 0);
    assert_eq!(count_writes(&sim.trace(), frame::CNTP_CTL.offset), 1);
    sim.advance(ms(1));
    assert_eq!(sim.asserted_vectors(), vec![0]);
    assert!(timer.handle_irq());
    let regs = timer.into_regs();
    assert_eq!(regs.ctl(Timer::Phys).0, 0b111);
}

#[test]
fn rate_override_and_erratum() {
    let e = arm_timer::quirks::erratum_for_dt_property("fsl,erratum-a008585").unwrap();
    let cfg = Config {
        rate_override: Some(24_000_000),
        erratum: Some(e),
        ..Config::for_cpu(Timer::Virt, None)
    };
    let (_sim, timer) = world_with(ModelConfig::default(), cfg);
    assert_eq!(timer.rate(), 24_000_000);
    assert!(timer.has_unstable_counter());
    timer.set_user_access();
    assert!(
        !timer.regs().cntkctl().is_set(Cntkctl::EL0VCTEN),
        "unstable counter: trap EL0 reads"
    );
}
