//! Property tests driving the driver against the model: any tick rate the
//! counter can hold is what the chip ends up running at, any delta in the
//! clockevent bounds is the count the chip loads, a latched read follows
//! the model's counting element, and channel 2's one-shot ends on time.

mod common;

use common::*;
use pit::regs::PIT_TICK_RATE;
use pit::wire::{Channel, MAX_DELTA, MIN_DELTA, Mode, latch_for_hz, ns_to_ticks};
use pit::{Error, Invalid};
use pit_model::ModelConfig;
use proptest::prelude::*;
use sim::Width;

/// Slack on a count read against the elapsed time: the model reads
/// `cx.now()` exactly, so this only absorbs rounding (kept generous).
const SLACK: u32 = 125;

proptest! {
    #![proptest_config(ProptestConfig::with_cases(64))]

    #[test]
    fn periodic_rate_is_what_the_chip_runs(hz in 19u32..=PIT_TICK_RATE) {
        let (sim, pit) = world(ModelConfig::default());
        let latch = pit.set_periodic(hz).unwrap();
        prop_assert_eq!(Ok(latch), latch_for_hz(hz));
        sim.tick();
        let (mode, reload) = sim.with_device(|m, _| (m.mode(Channel::Ch0), m.reload(Channel::Ch0)));
        prop_assert_eq!(mode, Mode::RateGenerator);
        prop_assert_eq!(reload, u32::from(latch));
        // Exactly one control word and two data bytes, all bytes.
        let trace = sim.trace();
        prop_assert_eq!(trace.len(), 3);
        prop_assert!(writes(&trace, 3).iter().all(|&(w, _)| w == Width::W8));
    }

    #[test]
    fn rates_below_19_hz_are_rejected_without_a_write(hz in 0u32..19) {
        let (sim, pit) = world(ModelConfig::default());
        prop_assert_eq!(pit.set_periodic(hz), Err(Error::Invalid(Invalid::Frequency(hz))));
        prop_assert!(sim.trace().is_empty());
    }

    #[test]
    fn next_event_loads_delta_or_rejects(delta: u16) {
        let (sim, pit) = world(ModelConfig::default());
        pit.set_oneshot();
        sim.clear_trace();
        let r = pit.set_next_event(delta);
        if (MIN_DELTA..=MAX_DELTA).contains(&delta) {
            prop_assert!(r.is_ok());
            sim.tick();
            let reload = sim.with_device(|m, _| m.reload(Channel::Ch0));
            prop_assert_eq!(reload, u32::from(delta));
        } else {
            prop_assert_eq!(r, Err(Error::Invalid(Invalid::Delta(delta))));
            prop_assert!(sim.trace().is_empty());
        }
    }

    #[test]
    fn latched_count_tracks_the_counter(hz in 19u32..=1000, after_us in 0u64..50_000) {
        let (sim, pit) = world(ModelConfig::default());
        let latch = u32::from(pit.set_periodic(hz).unwrap());
        sim.tick();
        sim.advance(us(after_us));
        let got = u32::from(pit.read_count(Channel::Ch0));
        let model = u32::from(sim.with_device(|m, cx| m.count(cx.now(), Channel::Ch0)));
        prop_assert_eq!(got, model, "the latch reads the counting element");
        // Mode 2 counts latch..=1 and reloads.
        prop_assert!((1..=latch).contains(&got), "{} not in 1..={}", got, latch);
        let elapsed = ns_to_ticks(after_us * 1000) % u64::from(latch);
        let expect = latch - elapsed as u32;
        let diff = expect.abs_diff(got).min(latch - expect.abs_diff(got));
        prop_assert!(diff <= SLACK, "expect {} got {} (latch {})", expect, got, latch);
    }

    #[test]
    fn channel2_oneshot_ends_on_time(ms_window in 1u32..=54) {
        let (sim, pit) = world(ModelConfig { gate2_high: true, ..ModelConfig::default() });
        let latch = pit.channel2_oneshot_ms(ms_window).unwrap();
        sim.tick();
        let ns = u64::from(latch) * 1_000_000_000 / u64::from(PIT_TICK_RATE);
        sim.advance(core::time::Duration::from_nanos(ns.saturating_sub(200_000)));
        prop_assert!(!sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch2)), "OUT early");
        sim.advance(us(400));
        prop_assert!(sim.with_device(|m, cx| m.out(cx.now(), Channel::Ch2)), "OUT late");
    }

    #[test]
    fn read_back_reports_what_was_programmed(hz in 19u32..=PIT_TICK_RATE, oneshot: bool) {
        let (_sim, pit) = world(ModelConfig::default());
        let want = if oneshot {
            pit.set_oneshot();
            pit.set_next_event(MAX_DELTA).unwrap();
            Mode::SoftwareStrobe
        } else {
            pit.set_periodic(hz).unwrap();
            Mode::RateGenerator
        };
        let s = pit.read_back(Channel::Ch0).unwrap();
        prop_assert_eq!(s.mode, want);
        prop_assert!(!s.bcd);
        // A read-back of the status leaves the count readable.
        let c = pit.read_count(Channel::Ch0);
        prop_assert!(c > 0);
    }
}
