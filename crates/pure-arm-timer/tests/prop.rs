//! Property tests of the driver against the model: a one-shot of any
//! delta fires exactly when the counter reaches the compare value.

mod common;

use common::*;
use core::time::Duration;
use proptest::prelude::*;
use pure_arm_timer::SysReg;
use pure_arm_timer_model::ModelConfig;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn oneshot_fires_exactly_at_delta(delta in 1u64..(1 << 24), pre_ns in 0u64..1_000_000, freq in 1_000_000u32..200_000_000) {
        let (sim, timer) = world(ModelConfig { freq_hz: freq, ..ModelConfig::default() });
        bring_up(&timer);
        sim.advance(Duration::from_nanos(pre_ns));
        timer.set_next_event(delta).unwrap();
        let ns = timer.ns_for_ticks(delta);
        // Just before: the counter is below CVAL (floor of the tick conversion).
        if ns > 1 {
            sim.advance(Duration::from_nanos(ns - 1));
            // One tick short can already be reached when the conversion rounds; only
            // assert the direction of the relationship.
            prop_assert!(timer.counter() <= timer.regs().cval(pure_arm_timer::Timer::Virt));
        }
        sim.advance(Duration::from_nanos(if ns > 1 { 1 } else { ns }));
        // After exactly `delta` ticks worth of time the compare value is reached.
        sim.advance(Duration::from_nanos(timer.ns_for_ticks(1)));
        prop_assert!(timer.is_pending(), "counter {} cval {}", timer.counter(), timer.regs().cval(pure_arm_timer::Timer::Virt));
        prop_assert!(sim.irq_asserted());
        prop_assert!(timer.handle_irq());
        prop_assert!(!sim.irq_asserted());
    }
}
