//! Counter arithmetic: ticks to nanoseconds and back, the counter width
//! Linux infers from the rate (`arch_counter_get_width`) and the largest
//! one-shot delta it will program (`__arch_timer_check_delta`).
//!
//! Everything is exact integer math in `u64` with no 128-bit intermediate,
//! so it is cheap on a 32-bit host and provable with Kani: a quotient and a
//! remainder, each scaled separately.

/// Nanoseconds per second.
pub const NSEC_PER_SEC: u64 = 1_000_000_000;

/// The architecture's guarantee: the counter rolls over no sooner than 40
/// years after reset (`MIN_ROLLOVER_SECS`, Arm ARM D11.1.2).
pub const MIN_ROLLOVER_SECS: u64 = 40 * 365 * 24 * 3600;

/// `ticks` counter ticks at `freq` Hz, in nanoseconds (saturating).
///
/// `ticks / freq` whole seconds scaled by `NSEC_PER_SEC`, plus the
/// remainder scaled exactly; the remainder product is below `2^62` for
/// any 32-bit frequency, so nothing wraps. `freq == 0` yields zero.
#[inline]
#[must_use]
pub const fn ticks_to_ns(ticks: u64, freq: u32) -> u64 {
    if freq == 0 {
        return 0;
    }
    let f = freq as u64;
    let secs = ticks / f;
    let rem = ticks % f;
    secs.saturating_mul(NSEC_PER_SEC)
        .saturating_add(rem * NSEC_PER_SEC / f)
}

/// Ticks at `freq` Hz that cover at least `ns` nanoseconds (rounded up, so
/// a sleep programmed from it never ends early; saturating).
#[inline]
#[must_use]
pub const fn ns_to_ticks(ns: u64, freq: u32) -> u64 {
    let f = freq as u64;
    let secs = ns / NSEC_PER_SEC;
    let rem = ns % NSEC_PER_SEC;
    secs.saturating_mul(f)
        .saturating_add((rem * f).div_ceil(NSEC_PER_SEC))
}

/// The counter width Linux infers from the rate (`arch_counter_get_width`):
/// enough bits for a 40-year roll-over, clamped to `56..=64`.
#[inline]
#[must_use]
pub const fn counter_width(freq: u32) -> u32 {
    let min_cycles = MIN_ROLLOVER_SECS.saturating_mul(freq as u64);
    // ilog2(min_cycles - 1) + 1, with ilog2(0) treated as 0 like Linux's fls.
    let w = if min_cycles <= 1 {
        1
    } else {
        64 - (min_cycles - 1).leading_zeros()
    };
    if w < 56 {
        56
    } else if w > 64 {
        64
    } else {
        w
    }
}

/// `CLOCKSOURCE_MASK(width)`: the largest delta a `width`-bit timer takes.
#[inline]
#[must_use]
pub const fn max_delta(width: u32) -> u64 {
    if width >= 64 {
        u64::MAX
    } else {
        (1u64 << width) - 1
    }
}

/// `__arch_timer_check_delta`: the maximum one-shot delta for a CPU, 31
/// bits when `CVAL` is implemented in terms of `TVAL` (X-Gene 1), else the
/// inferred counter width.
#[inline]
#[must_use]
pub const fn check_delta(freq: u32, broken_cval: bool) -> u64 {
    if broken_cval {
        max_delta(31)
    } else {
        max_delta(counter_width(freq))
    }
}

/// Divide and round to nearest (`DIV_ROUND_CLOSEST` for non-negative
/// operands); `d == 0` yields zero.
#[inline]
#[must_use]
pub const fn div_round_closest(n: u64, d: u64) -> u64 {
    if d == 0 {
        return 0;
    }
    (n + d / 2) / d
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_values() {
        assert_eq!(ticks_to_ns(62_500_000, 62_500_000), NSEC_PER_SEC);
        assert_eq!(ticks_to_ns(1, 62_500_000), 16);
        assert_eq!(ticks_to_ns(1, 1_000_000_000), 1);
        assert_eq!(ticks_to_ns(5, 0), 0);
        assert_eq!(ns_to_ticks(16, 62_500_000), 1);
        assert_eq!(ns_to_ticks(17, 62_500_000), 2, "rounds up");
        assert_eq!(ns_to_ticks(NSEC_PER_SEC, 24_000_000), 24_000_000);
        assert_eq!(ns_to_ticks(0, 100), 0);
        assert_eq!(ticks_to_ns(u64::MAX, 1), u64::MAX, "saturates");
        assert_eq!(ns_to_ticks(u64::MAX, u32::MAX), u64::MAX, "saturates");
        // QEMU virt (62.5 MHz) needs 57 bits for 40 years, a 1 GHz counter 61.
        assert_eq!(counter_width(62_500_000), 57);
        assert_eq!(counter_width(1_000_000_000), 61);
        assert_eq!(counter_width(0), 56);
        assert_eq!(counter_width(u32::MAX), 63);
        assert_eq!(max_delta(31), 0x7fff_ffff);
        assert_eq!(max_delta(56), (1 << 56) - 1);
        assert_eq!(max_delta(64), u64::MAX);
        assert_eq!(check_delta(62_500_000, true), 0x7fff_ffff);
        assert_eq!(check_delta(62_500_000, false), (1 << 57) - 1);
        assert_eq!(div_round_closest(7, 2), 4);
        assert_eq!(div_round_closest(5, 2), 3);
        assert_eq!(div_round_closest(1, 0), 0);
    }

    proptest! {
        /// Exact against the obvious 128-bit formula.
        #[test]
        fn ticks_to_ns_matches_u128(ticks: u64, freq in 1u32..) {
            let want = u128::from(ticks) * u128::from(NSEC_PER_SEC) / u128::from(freq);
            let want = u64::try_from(want).unwrap_or(u64::MAX);
            prop_assert_eq!(ticks_to_ns(ticks, freq), want);
        }

        /// Ceiling of the 128-bit formula.
        #[test]
        fn ns_to_ticks_matches_u128(ns: u64, freq: u32) {
            let want = (u128::from(ns) * u128::from(freq)).div_ceil(u128::from(NSEC_PER_SEC));
            let want = u64::try_from(want).unwrap_or(u64::MAX);
            prop_assert_eq!(ns_to_ticks(ns, freq), want);
        }

        /// A sleep converted to ticks and back covers the requested time.
        #[test]
        fn round_trip_never_undershoots(ns in 0u64..(1 << 40), freq in 1u32..) {
            let t = ns_to_ticks(ns, freq);
            prop_assert!(ticks_to_ns(t, freq) >= ns);
        }

        /// The width is monotone in the rate and always in range.
        #[test]
        fn width_in_range(a: u32, b: u32) {
            let (lo, hi) = (a.min(b), a.max(b));
            prop_assert!((56..=64).contains(&counter_width(lo)));
            prop_assert!(counter_width(lo) <= counter_width(hi));
            prop_assert!(max_delta(counter_width(lo)) >= MIN_ROLLOVER_SECS.saturating_mul(u64::from(lo)) - 1 || lo == 0);
        }
    }
}
