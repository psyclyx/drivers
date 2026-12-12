//! Counter arithmetic: the pure core of `hpet_enable()`'s frequency
//! derivation, the clocksource `mult`/`shift` computation, and the
//! clockevent rules of `hpet_clkevt_set_next_event()` /
//! `hpet_clkevt_set_state_periodic()`.

use crate::error::{Invalid, Unsupported};
use crate::regs::FSEC_PER_SEC;

/// `HPET_MIN_PERIOD`: 10^5 fs, "just for safety. If it is less than this,
/// then 32 bit HPET counter wraps around in less than 0.5 sec."
pub const HPET_MIN_PERIOD: u32 = 100_000;
/// `HPET_MAX_PERIOD`: 10^8 fs, "as in HPET spec".
pub const HPET_MAX_PERIOD: u32 = 100_000_000;
/// `HPET_MIN_CYCLES`: an event closer than this to the counter after the
/// comparator write is reported as elapsed.
pub const HPET_MIN_CYCLES: u32 = 128;
/// `HPET_MIN_PROG_DELTA`: `HPET_MIN_CYCLES + HPET_MIN_CYCLES / 2`, the
/// minimum delta Linux registers the clockevent with.
pub const HPET_MIN_PROG_DELTA: u32 = HPET_MIN_CYCLES + (HPET_MIN_CYCLES >> 1);
/// The maximum delta Linux registers the clockevent with
/// (`clockevents_config_and_register(..., 0x7FFFFFFF)`).
pub const MAX_DELTA: u32 = 0x7fff_ffff;
/// Nanoseconds per second.
pub const NSEC_PER_SEC: u64 = 1_000_000_000;

/// `hpet_enable()`: "The period is a femtoseconds value. Convert it to a
/// frequency", after the `HPET_MIN_PERIOD..=HPET_MAX_PERIOD` sanity check.
#[inline]
pub const fn frequency_hz(period_fs: u32) -> Result<u64, Unsupported> {
    if period_fs < HPET_MIN_PERIOD || period_fs > HPET_MAX_PERIOD {
        return Err(Unsupported::Period(period_fs));
    }
    Ok(FSEC_PER_SEC / period_fs as u64)
}

/// Counter ticks to nanoseconds: `ticks * period_fs / 10^6`, exact in a
/// 128-bit intermediate (the result fits a `u64` for any `u64` tick count
/// at any legal period: 2^64 · 10^8 / 10^6 < 2^71, truncated to the
/// nanoseconds that fit).
#[inline]
#[must_use]
pub const fn ticks_to_ns(ticks: u64, period_fs: u32) -> u64 {
    ((ticks as u128 * period_fs as u128) / 1_000_000) as u64
}

/// Nanoseconds to counter ticks at `freq_hz`: `ns * freq / 10^9`, which
/// is what `hpet_clkevt_set_state_periodic()`'s `(NSEC_PER_SEC / HZ) *
/// evt->mult >> evt->shift` approximates.
#[inline]
#[must_use]
pub const fn ns_to_ticks(ns: u64, freq_hz: u64) -> u64 {
    ((ns as u128 * freq_hz as u128) / NSEC_PER_SEC as u128) as u64
}

/// `hpet_cnt_ahead(c1, c2)`: is counter value `c1` ahead of `c2`, in
/// 32-bit wrapping arithmetic? (`(s32)(c2 - c1) < 0`.)
#[inline]
#[must_use]
pub const fn cnt_ahead(c1: u32, c2: u32) -> bool {
    c2.wrapping_sub(c1).cast_signed() < 0
}

/// The `-ETIME` decision of `hpet_clkevt_set_next_event()`: after writing
/// `cmp`, the counter read back as `now`; the event stands only if it is
/// at least [`HPET_MIN_CYCLES`] ahead (`(s32)(cmp - now) >= HPET_MIN_CYCLES`).
#[inline]
#[must_use]
pub const fn next_event_ok(cmp: u32, now: u32) -> bool {
    cmp.wrapping_sub(now).cast_signed() >= HPET_MIN_CYCLES.cast_signed()
}

/// The comparator delta for a periodic clockevent of `period_ns` at
/// `freq_hz`, bounded as Linux's clockevent registration bounds it
/// (`HPET_MIN_PROG_DELTA..=0x7fffffff`).
#[inline]
pub const fn periodic_delta(period_ns: u64, freq_hz: u64) -> Result<u32, Invalid> {
    let ticks = ns_to_ticks(period_ns, freq_hz);
    if ticks < HPET_MIN_PROG_DELTA as u64 || ticks > MAX_DELTA as u64 {
        return Err(Invalid::Period { period_ns, ticks });
    }
    Ok(ticks as u32)
}

/// A clocksource's `mult`/`shift` pair: `ns = (cycles * mult) >> shift`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MultShift {
    /// Multiplier.
    pub mult: u32,
    /// Right shift.
    pub shift: u32,
}

impl MultShift {
    /// `clocks_calc_mult_shift(from, to, maxsec)` (kernel/time/clocksource.c):
    /// the most precise `mult`/`shift` converting a `from` Hz counter into
    /// `to` Hz units such that `maxsec` seconds of counter do not overflow
    /// 64 bits. For an HPET clocksource `from = hpet_freq`, `to =
    /// NSEC_PER_SEC`, `maxsec` from `clocks_calc_max_nsecs`'s caller
    /// (`clocksource_register_hz` passes a few hundred seconds).
    #[must_use]
    pub const fn calc(from: u32, to: u32, maxsec: u32) -> Self {
        // Calculate the shift factor which is limiting the conversion range.
        let mut sftacc: u32 = 32;
        let mut tmp: u64 = (maxsec as u64 * from as u64) >> 32;
        while tmp != 0 {
            tmp >>= 1;
            sftacc -= 1;
        }
        // Find the conversion shift/mult pair which has the best accuracy
        // and fits the maxsec conversion range.
        let mut sft: u32 = 32;
        while sft > 0 {
            tmp = (to as u64) << sft;
            tmp += from as u64 / 2;
            tmp /= from as u64;
            if (tmp >> sftacc) == 0 {
                break;
            }
            sft -= 1;
        }
        Self {
            mult: tmp as u32,
            shift: sft,
        }
    }

    /// `clocksource_cyc2ns`: `(cycles * mult) >> shift`.
    #[inline]
    #[must_use]
    pub const fn cyc2ns(&self, cycles: u64) -> u64 {
        ((cycles as u128 * self.mult as u128) >> self.shift) as u64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn qemu_frequency() {
        assert_eq!(frequency_hz(10_000_000), Ok(100_000_000));
        assert_eq!(frequency_hz(69_841_279), Ok(14_318_179)); // ICH HPET, 14.318 MHz
        assert_eq!(frequency_hz(0), Err(Unsupported::Period(0)));
        assert_eq!(
            frequency_hz(HPET_MAX_PERIOD + 1),
            Err(Unsupported::Period(HPET_MAX_PERIOD + 1))
        );
        assert_eq!(ticks_to_ns(100_000_000, 10_000_000), NSEC_PER_SEC);
        assert_eq!(ns_to_ticks(1_000_000, 100_000_000), 100_000);
        assert_eq!(periodic_delta(1_000_000, 100_000_000), Ok(100_000));
        assert!(periodic_delta(100, 100_000_000).is_err());
        assert!(periodic_delta(30_000_000_000, 100_000_000).is_err());
        assert!(cnt_ahead(10, 5));
        assert!(!cnt_ahead(5, 10));
        assert!(cnt_ahead(5, u32::MAX - 5)); // wrapped: 5 is ahead of 0xfffffffa
        assert!(next_event_ok(1000, 0));
        assert!(!next_event_ok(100, 0));
        assert!(!next_event_ok(0, 100));
    }

    #[test]
    fn mult_shift_matches_linux() {
        // 100 MHz -> ns, 600 s range: mult 10, shift 0 is exact; Linux
        // picks the largest shift that fits, so check the conversion is
        // exact for the QEMU frequency.
        let ms = MultShift::calc(100_000_000, 1_000_000_000, 600);
        assert_eq!(ms.cyc2ns(100_000_000), NSEC_PER_SEC);
        assert_eq!(ms.cyc2ns(1), 10);
        // 14.318 MHz
        let ms = MultShift::calc(14_318_179, 1_000_000_000, 600);
        let ns = ms.cyc2ns(14_318_179);
        assert!(
            (ns.cast_signed() - NSEC_PER_SEC.cast_signed()).abs() < 1000,
            "{ns}"
        );
    }

    proptest! {
        #[test]
        fn ticks_ns_roundtrip_within_the_rounding_bound(ticks in 0u64..(1u64 << 40), period in HPET_MIN_PERIOD..=HPET_MAX_PERIOD) {
            let freq = frequency_hz(period).unwrap();
            let ns = ticks_to_ns(ticks, period);
            let back = ns_to_ticks(ns, freq);
            // Two losses: the frequency is rounded down (error grows with
            // ticks * period / 10^15), and ticks_to_ns truncates to whole
            // nanoseconds, which is up to freq / 10^9 ticks (10 at the
            // shortest legal period).
            let slack = (u128::from(ticks) * u128::from(period) / 1_000_000_000_000_000) as u64
                + freq / 1_000_000_000
                + 2;
            prop_assert!(back <= ticks && ticks - back <= slack, "{ticks} -> {ns} -> {back}");
        }

        #[test]
        fn periodic_delta_accepts_exactly_the_clockevent_bounds(
            period_ns in 0u64..(1u64 << 40),
            period in HPET_MIN_PERIOD..=HPET_MAX_PERIOD,
        ) {
            let freq = frequency_hz(period).unwrap();
            // Model: the tick count in exact arithmetic, then the bounds.
            let ticks = u128::from(period_ns) * u128::from(freq) / 1_000_000_000;
            let ok = (u128::from(HPET_MIN_PROG_DELTA)..=u128::from(MAX_DELTA)).contains(&ticks);
            match periodic_delta(period_ns, freq) {
                Ok(d) => prop_assert!(ok && u128::from(d) == ticks),
                Err(Invalid::Period { ticks: t, .. }) => prop_assert!(!ok && u128::from(t) == ticks),
                Err(e) => prop_assert!(false, "{e:?}"),
            }
        }

        #[test]
        fn cnt_ahead_is_signed_difference(a: u32, b: u32) {
            prop_assert_eq!(cnt_ahead(a, b), b.wrapping_sub(a).cast_signed() < 0);
            // Antisymmetric except exactly half the range apart.
            prop_assert_eq!(
                cnt_ahead(a, b) && cnt_ahead(b, a),
                a.wrapping_sub(b) == 0x8000_0000
            );
        }

        #[test]
        fn cnt_ahead_half_range_is_both_ways(a: u32) {
            let b = a.wrapping_add(0x8000_0000);
            prop_assert!(cnt_ahead(a, b) && cnt_ahead(b, a));
        }

        #[test]
        fn mult_shift_accuracy(from in 1_000_000u32..=1_000_000_000, maxsec in 1u32..=3600) {
            let ms = MultShift::calc(from, 1_000_000_000, maxsec);
            // One second of cycles converts to a second within 0.1 %.
            let ns = ms.cyc2ns(u64::from(from));
            prop_assert!((ns as i128 - NSEC_PER_SEC as i128).abs() < NSEC_PER_SEC as i128 / 1000, "{from} {maxsec} {ms:?} {ns}");
            // maxsec seconds do not overflow 64 bits.
            let cycles = u64::from(from) * u64::from(maxsec);
            prop_assert!((cycles as u128) * u128::from(ms.mult) < (1u128 << 64));
        }
    }
}
