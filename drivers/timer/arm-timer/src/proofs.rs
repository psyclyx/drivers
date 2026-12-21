//! Kani bounded proofs for the pure functions.
//!
//! Compiled only under `cargo kani` (`cfg(kani)`). Symbolic widths are
//! bounded before any arithmetic on them.

#![allow(dead_code)]

use crate::clock::{MIN_ROLLOVER_SECS, check_delta, counter_width, div_round_closest, max_delta};
use crate::evtstream::{
    EVT_STREAM_FREQ, cntkctl_for_evtstream, cntkctl_user_access, evtstream_divider,
};
use crate::quirks::{has_broken_cval, midr};
use crate::regs::Cntkctl;

// `ticks_to_ns` / `ns_to_ticks` are not proven here: their correctness is the
// equivalence of 64-bit division circuits (`(t / f) * 1e9 + (t % f) * 1e9 / f ==
// t * 1e9 / f`), which CBMC does not settle in reasonable time even for one
// concrete `f` (over three minutes for a single rate). They are checked by
// the `clock` proptests against `u128` reference arithmetic
// (`ticks_to_ns_matches_u128`, `ns_to_ticks_matches_u128`,
// `round_trip_never_undershoots`) instead.

/// The inferred width is in `56..=64`, covers the 40-year roll-over, and
/// `max_delta` is monotone in it; a broken `CVAL` always gives 31 bits.
#[kani::proof]
fn width_and_delta() {
    let freq: u32 = kani::any();
    let w = counter_width(freq);
    assert!((56..=64).contains(&w));
    let cycles = MIN_ROLLOVER_SECS.saturating_mul(u64::from(freq));
    if w < 64 {
        assert!(max_delta(w) >= cycles.saturating_sub(1));
    }
    assert_eq!(check_delta(freq, true), 0x7fff_ffff);
    assert_eq!(check_delta(freq, false), max_delta(w));
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a <= b && b <= 64);
    assert!(max_delta(a) <= max_delta(b));
}

/// `div_round_closest` rounds to the nearest integer.
#[kani::proof]
fn round_closest() {
    let n: u64 = kani::any();
    let d: u64 = kani::any();
    kani::assume(n < 1 << 40 && d != 0 && d < 1 << 20);
    let q = div_round_closest(n, d);
    // |q*d - n| <= d/2
    let back = q * d;
    let diff = if back > n { back - n } else { n - back };
    assert!(diff <= d / 2 || (diff == d.div_ceil(2) && d % 2 == 1 && back > n));
    assert_eq!(div_round_closest(n, 0), 0);
}

/// The event stream divider is the closest power of two to the ideal
/// divisor (within a factor of two either way), and the `CNTKCTL`
/// encoding keeps `EVNTI` in its 4-bit field and the other bits intact.
#[kani::proof]
fn evtstream_divider_and_encoding() {
    let rate: u32 = kani::any();
    let d = evtstream_divider(rate);
    let div = u64::from(rate / EVT_STREAM_FREQ / 2);
    if div == 0 {
        assert_eq!(d, 0);
    } else {
        assert!(d <= 31);
        assert!(1u64 << d <= 2 * div);
        if d > 0 {
            assert!(1u64 << (d - 1) <= div);
        }
    }
    let init: u32 = kani::any();
    let ecv: bool = kani::any();
    let k = cntkctl_for_evtstream(Cntkctl(init), d, ecv);
    assert!(k.is_set(Cntkctl::EVNTEN));
    assert!(k.get(Cntkctl::EVNTI) <= 15);
    assert_eq!(k.is_set(Cntkctl::EVNTIS), ecv && d > 15);
    let keep = !(Cntkctl::EVNTI.mask() | Cntkctl::EVNTEN.mask() | Cntkctl::EVNTIS.mask());
    assert_eq!(k.0 & keep, init & keep);
    let vct: bool = kani::any();
    let u = cntkctl_user_access(Cntkctl(init), vct);
    assert_eq!(u.is_set(Cntkctl::EL0VCTEN), vct);
    assert!(!u.is_set(Cntkctl::EL0PCTEN) && !u.is_set(Cntkctl::EL0PTEN));
    assert!(!u.is_set(Cntkctl::EL0VTEN) && !u.is_set(Cntkctl::EVNTEN));
}

/// `has_broken_cval` is exactly the X-Gene Potenza MIDR pattern.
#[kani::proof]
fn broken_cval_is_xgene_potenza() {
    let m: u32 = kani::any();
    let want = midr::implementer(m) == 0x50 && midr::partnum(m) == 0 && midr::variant(m) == 0;
    assert_eq!(has_broken_cval(m), want);
}

/// All access grants, including unrelated bits.
#[kani::proof]
fn frame_access() {
    let virt: bool = kani::any();
    let access: u32 = kani::any();
    let v = virt && access & 0x12 == 0x12;
    let p = access & 0x21 == 0x21;
    let selected = crate::control::granted(virt, access);
    assert!(matches!(selected, Some(crate::Timer::Virt)) == v);
    assert!(matches!(selected, Some(crate::Timer::Phys)) == (p && !v));
    assert!(selected.is_some() == (v || p));
}
