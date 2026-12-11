//! Property tests against direct models: the rational approximation
//! against a brute-force search, the divider's rate and limits, and the
//! LTR encoding round trip.

use intel_lpss::wire::clock::{FD_MAX, rational_best_approximation, set_rate};
use intel_lpss::wire::ltr::{ltr_us, ltr_value};
use proptest::prelude::*;

/// |a/b - x/y| compared as cross products (u128, no rounding).
fn err(a: u64, b: u64, x: u64, y: u64) -> (u128, u128) {
    let (a, b, x, y) = (u128::from(a), u128::from(b), u128::from(x), u128::from(y));
    ((a * y).abs_diff(x * b), b * y)
}

fn closer(e1: (u128, u128), e2: (u128, u128)) -> bool {
    e1.0 * e2.1 < e2.0 * e1.1
}

proptest! {
    /// No fraction within the limits is strictly closer than Linux's.
    #[test]
    fn rational_is_a_best_approximation(
        n in 1u64..100_000, d in 1u64..100_000, max_n in 1u64..48, max_d in 1u64..48,
    ) {
        let (bn, bd) = rational_best_approximation(n, d, max_n, max_d);
        prop_assert!(bn <= max_n && bd <= max_d && bd >= 1);
        let best = err(bn, bd, n, d);
        for q in 1..=max_d {
            for p in 0..=max_n {
                prop_assert!(!closer(err(p, q, n, d), best),
                    "{p}/{q} beats {bn}/{bd} for {n}/{d}");
            }
        }
    }

    /// A fraction that fits is found exactly (in lowest terms).
    #[test]
    fn exact_fractions_are_found(p in 1u64..5000, q in 1u64..5000, k in 1u64..1000) {
        let (bn, bd) = rational_best_approximation(p * k, q * k, FD_MAX.into(), FD_MAX.into());
        prop_assert_eq!(bn * q, p * bd);
    }

    /// The divider stays within its fields, never speeds the clock up,
    /// passes it through at or above the input, and the rate it reports
    /// is what M and N give.
    #[test]
    fn divider_limits(rate in 1u64..300_000_000, parent in prop_oneof![
        Just(100_000_000u64), Just(120_000_000), Just(133_000_000), Just(216_000_000)]) {
        let (d, actual) = set_rate(rate, parent);
        prop_assert!(d.m >= 1 && d.n >= 1 && d.m <= FD_MAX && d.n <= FD_MAX);
        prop_assert!(d.m <= d.n);
        prop_assert_eq!(actual, parent * u64::from(d.m) / u64::from(d.n));
        if rate >= parent {
            prop_assert_eq!(actual, parent);
        } else {
            // Close to the rate times the power of two the prescaler takes.
            let scale = (64 - (parent / rate - 1).leading_zeros()).saturating_sub(15);
            let want = rate << scale;
            prop_assert!(actual.abs_diff(want) * 1000 <= want, "{rate} -> {actual} (want {want})");
        }
    }

    /// The LTR encoding reports what was asked, to the unit it can hold.
    #[test]
    fn ltr_round_trip(us in 0u32..100_000, cur in any::<u32>()) {
        let v = ltr_value(cur, Some(us));
        let want = if us <= 0x3ff { us } else { (us >> 5).min(0x3ff) << 5 };
        prop_assert_eq!(ltr_us(v), Some(want));
        // Bits outside REQ, SCALE and VALUE are the register's own.
        prop_assert_eq!(v & !0x8fff, cur & !0x8fff);
        prop_assert_eq!(ltr_us(ltr_value(cur, None)), None);
    }
}
