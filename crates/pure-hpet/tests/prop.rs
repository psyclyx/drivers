//! Property tests of the driver against the model: the counter the driver
//! reads tracks virtual time at the period for any legal period; a
//! one-shot armed `delta` ahead fires exactly when the counter reaches
//! the comparator, never before; `set_next_event`'s verdict agrees with
//! a shadow of Linux's arithmetic.

mod common;

use common::*;
use core::time::Duration;
use proptest::prelude::*;
use pure_hpet::wire::{HPET_MAX_PERIOD, HPET_MIN_PERIOD};
use pure_hpet::{Error, Trigger};
use pure_hpet_model::ModelConfig;
use pure_hw::Mmio;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn counter_tracks_time_at_any_period(period in HPET_MIN_PERIOD..=HPET_MAX_PERIOD, advance_us in 1u64..100_000) {
        let (sim, mut ctrl) = world(ModelConfig { period_fs: period, ..ModelConfig::default() });
        bring_up(&sim, &mut ctrl);
        let c0 = ctrl.read_counter64();
        sim.advance(Duration::from_micros(advance_us));
        let c1 = ctrl.read_counter64();
        let expect = advance_us * 1_000 * 1_000_000 / u64::from(period);
        let got = c1 - c0;
        prop_assert!(got <= expect + 1 && got + 1 >= expect, "{got} vs {expect}");
        // And the driver's conversion agrees with the model's time, to the
        // one tick two floored counter reads may gain.
        let ns = ctrl.ticks_to_ns(got);
        let tick_ns = u64::from(period).div_ceil(1_000_000);
        prop_assert!(ns <= advance_us * 1000 + tick_ns, "{ns} ns for {advance_us} us");
        prop_assert!(ns + 2 * tick_ns >= advance_us * 1000, "{ns} ns for {advance_us} us");
    }

    #[test]
    fn oneshot_fires_exactly_at_the_comparator(delta in 200u32..5_000_000, n in 0u8..3) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        let mut t = timer(&sim, &ctrl, n);
        t.set_trigger(Trigger::Level);
        t.set_state_oneshot();
        let before = t.read_counter();
        t.set_next_event(delta).unwrap();
        let ns = ctrl.ticks_to_ns(u64::from(delta));
        // Just before: nothing.
        if ns > 20 {
            sim.advance(Duration::from_nanos(ns - 20));
            prop_assert!(!t.is_pending(), "fired early at delta {delta}");
            sim.advance(Duration::from_nanos(20));
        } else {
            sim.advance(Duration::from_nanos(ns));
        }
        prop_assert!(t.is_pending(), "did not fire at delta {delta} (counter {} cmp {})", t.read_counter(), t.comparator());
        prop_assert_eq!(t.comparator().wrapping_sub(before), delta);
        prop_assert_eq!(sim.with_device(|m, _| m.fired(n)), 1);
    }

    #[test]
    fn next_event_verdict_matches_linux(delta: u32, start: u32) {
        let (sim, mut ctrl) = world(ModelConfig::default());
        bring_up(&sim, &mut ctrl);
        ctrl.stop_counter();
        sim.mmio().write(pure_hpet::regs::HPET_COUNTER, start);
        let mut t = timer(&sim, &ctrl, 0);
        t.set_state_oneshot();
        let r = t.set_next_event(delta);
        // Counter frozen: cnt = start + delta, re-read = start.
        let res = (start.wrapping_add(delta)).wrapping_sub(start).cast_signed();
        let linux_ok = res >= 128;
        prop_assert_eq!(r.is_ok(), linux_ok);
        if !linux_ok {
            prop_assert_eq!(r, Err(Error::Elapsed));
        }
    }
}
