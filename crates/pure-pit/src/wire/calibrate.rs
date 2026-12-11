//! The arithmetic of `arch/x86/kernel/tsc.c`'s PIT-based TSC calibration,
//! over samples the caller took. The sampling loops themselves spin on
//! port `0x61` and `rdtsc`, which a pure driver cannot do; what it can do
//! is say exactly which count to program and what the samples mean.
//!
//! `pit_calibrate_tsc(latch, ms, loopmin)`: channel 2, mode 0, count
//! `latch`; spin until OUT goes high, recording how many times the port
//! was read and the smallest and largest TSC delta between reads; reject
//! the run if an SMI could have stretched it.
//!
//! `quick_pit_calibrate()`: count from `0xffff` and watch the MSB
//! decrement, keeping the TSC at each step until the error is below
//! 500 ppm.

use crate::regs::PIT_TICK_RATE;

/// `CAL_MS`: the first `pit_calibrate_tsc()` window.
pub const CAL_MS: u32 = 10;
/// `CAL_LATCH`: channel 2 count for `CAL_MS` (`PIT_TICK_RATE / (1000 / CAL_MS)`).
pub const CAL_LATCH: u16 = (PIT_TICK_RATE / (1000 / CAL_MS)) as u16;
/// `CAL_PIT_LOOPS`: fewer port reads than this means an SMI hit.
pub const CAL_PIT_LOOPS: u32 = 1000;
/// `CAL2_MS`: the second, longer window.
pub const CAL2_MS: u32 = 50;
/// `CAL2_LATCH`.
pub const CAL2_LATCH: u16 = (PIT_TICK_RATE / (1000 / CAL2_MS)) as u16;
/// `CAL2_PIT_LOOPS`.
pub const CAL2_PIT_LOOPS: u32 = 5000;
/// `MAX_QUICK_PIT_MS`.
pub const MAX_QUICK_PIT_MS: u32 = 50;
/// `MAX_QUICK_PIT_ITERATIONS`: MSB decrements observable in `MAX_QUICK_PIT_MS`.
pub const MAX_QUICK_PIT_ITERATIONS: u32 = MAX_QUICK_PIT_MS * PIT_TICK_RATE / 1000 / 256;
/// `pit_expect_msb()`'s bound on port reads per MSB value.
pub const EXPECT_MSB_READS: u32 = 50_000;
/// `pit_expect_msb()` wants more than this many reads to count the step.
pub const EXPECT_MSB_MIN_READS: u32 = 5;

/// The channel 2 count for a `ms` millisecond window (what `CAL_LATCH` /
/// `CAL2_LATCH` compute; `ms` must leave the count in 16 bits, i.e. at
/// most 54 ms).
#[inline]
#[must_use]
pub const fn latch_for_ms(ms: u32) -> Option<u16> {
    let count = PIT_TICK_RATE as u64 * ms as u64 / 1000;
    if count == 0 || count > 0xffff {
        None
    } else {
        Some(count as u16)
    }
}

/// What the `pit_calibrate_tsc()` loop collected.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PitSamples {
    /// TSC when channel 2 was started (`t1`).
    pub t1: u64,
    /// TSC when OUT was first seen high (`t2`).
    pub t2: u64,
    /// Port reads while waiting (`pitcnt`).
    pub reads: u32,
    /// Smallest TSC delta between two reads (`tscmin`).
    pub tsc_min: u64,
    /// Largest TSC delta between two reads (`tscmax`).
    pub tsc_max: u64,
}

impl PitSamples {
    /// Fresh samples with `t1` taken.
    #[must_use]
    pub const fn start(t1: u64) -> Self {
        Self {
            t1,
            t2: t1,
            reads: 0,
            tsc_min: u64::MAX,
            tsc_max: 0,
        }
    }
    /// Record one port read at TSC `now` while OUT was still low.
    #[inline]
    pub fn sample(&mut self, now: u64) {
        let delta = now.wrapping_sub(self.t2);
        self.t2 = now;
        if delta < self.tsc_min {
            self.tsc_min = delta;
        }
        if delta > self.tsc_max {
            self.tsc_max = delta;
        }
        self.reads += 1;
    }
}

/// `pit_calibrate_tsc()`'s result: TSC kHz (`delta / ms`), or `None` for
/// the sanity checks ("If we were not able to read the PIT more than
/// loopmin times, then we have been hit by a massive SMI. If the maximum
/// is 10 times larger than the minimum, then we got hit by an SMI as
/// well.").
#[inline]
#[must_use]
pub const fn pit_calibrate_tsc(s: &PitSamples, ms: u32, loopmin: u32) -> Option<u64> {
    if ms == 0 || s.reads < loopmin || s.tsc_max > 10 * s.tsc_min {
        return None;
    }
    Some(s.t2.wrapping_sub(s.t1) / ms as u64)
}

/// `quick_pit_calibrate()`'s fail-fast test after the first MSB step
/// (`i == 1`): "Extrapolate the error and fail fast if the error will
/// never be below 500 ppm."
#[inline]
#[must_use]
pub const fn quick_pit_hopeless(d1: u64, d2: u64, delta: u64) -> bool {
    d1 + d2 >= (delta * MAX_QUICK_PIT_ITERATIONS as u64) >> 11
}

/// `quick_pit_calibrate()`'s convergence test: "Iterate until the error
/// is less than 500 ppm" (`d1 + d2 < delta >> 11`).
#[inline]
#[must_use]
pub const fn quick_pit_converged(d1: u64, d2: u64, delta: u64) -> bool {
    d1 + d2 < delta >> 11
}

/// `quick_pit_calibrate()`'s result after `i` MSB decrements over a TSC
/// span of `delta`: `kHz = (delta * PIT_TICK_RATE) / (i * 256 * 1000)`.
#[inline]
#[must_use]
pub const fn quick_pit_khz(delta: u64, i: u32) -> Option<u64> {
    if i == 0 {
        return None;
    }
    Some((delta as u128 * PIT_TICK_RATE as u128 / (i as u128 * 256 * 1000)) as u64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_constants() {
        assert_eq!(CAL_LATCH, 11931);
        assert_eq!(CAL2_LATCH, 59659);
        assert_eq!(MAX_QUICK_PIT_ITERATIONS, 233);
        assert_eq!(latch_for_ms(10), Some(11931));
        assert_eq!(latch_for_ms(50), Some(59659));
        assert_eq!(latch_for_ms(55), None);
        assert_eq!(latch_for_ms(0), None);
    }

    #[test]
    fn calibrate_math() {
        // 1 GHz TSC over 50 ms: 50,000,000 cycles -> 1,000,000 kHz.
        let mut s = PitSamples::start(1000);
        for i in 1..=5000u64 {
            s.sample(1000 + i * 10_000);
        }
        assert_eq!(s.reads, 5000);
        assert_eq!(s.tsc_min, 10_000);
        assert_eq!(s.tsc_max, 10_000);
        assert_eq!(pit_calibrate_tsc(&s, 50, CAL2_PIT_LOOPS), Some(1_000_000));
        assert_eq!(pit_calibrate_tsc(&s, 50, 5001), None);
        s.tsc_max = 100_001;
        assert_eq!(pit_calibrate_tsc(&s, 50, 1), None);
        // quick_pit: 1 GHz, one MSB step = 256 ticks = 214.552 us; ten steps
        // are 1e9 * 2560 / 1193182 = 2_145_523 cycles.
        assert_eq!(quick_pit_khz(2_145_523, 10), Some(999_999));
        assert_eq!(quick_pit_khz(1, 0), None);
        assert!(quick_pit_converged(1, 1, 214_566 * 10));
        assert!(!quick_pit_converged(2000, 2000, 214_566 * 10));
        assert!(quick_pit_hopeless(30_000, 30_000, 214_566));
        assert!(!quick_pit_hopeless(1, 1, 214_566));
    }

    proptest! {
        #[test]
        fn khz_is_the_rate(tsc_hz in 100_000_000u64..=10_000_000_000, i in 1u32..=MAX_QUICK_PIT_ITERATIONS) {
            // delta = cycles for i*256 PIT ticks.
            let delta = tsc_hz * u64::from(i) * 256 / u64::from(PIT_TICK_RATE);
            let khz = quick_pit_khz(delta, i).unwrap();
            let want = tsc_hz / 1000;
            prop_assert!(khz.abs_diff(want) <= want / 10_000 + 1, "{khz} vs {want}");
        }
    }
}
