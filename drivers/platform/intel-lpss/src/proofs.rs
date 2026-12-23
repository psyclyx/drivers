//! Kani harnesses for the pure codecs. Run with
//! `scripts/kani.sh -p intel-lpss`.

use core::ops::ControlFlow;

use crate::regs::{Caps, ClockParams, LPSS_PRIV_LTR_SCALE_1US, LPSS_PRIV_LTR_SCALE_32US};
use crate::wire::Function;
use crate::wire::clock::{Divider, Expansion};
use crate::wire::ltr::{PM_QOS_LATENCY_ANY, ltr_us, ltr_value};

/// One step from any place in the expansion stays within the limits, ends
/// with a non-zero denominator, and otherwise leads to a place like the one
/// it began at, with a smaller `d`. By induction that holds for the result
/// of every expansion, however long.
#[kani::proof]
fn rational_within_limits() {
    let any = || u64::from(kani::any::<u8>());
    let (max_n, max_d) = (any(), any());
    kani::assume(max_n >= 1 && max_d >= 1);
    let valid = |at: &Expansion| {
        let first = (at.n0, at.d0, at.n1, at.d1) == (0, 1, 1, 0);
        at.n0 <= max_n
            && at.d0 <= max_d
            && at.n1 <= max_n
            && at.d1 <= max_d
            && (first || at.d1 >= 1 && at.n > at.d)
    };
    let (n, d) = (any(), any());
    kani::assume(d >= 1);
    assert!(valid(&Expansion::new(n, d)));

    let at = Expansion {
        n,
        d: any(),
        n0: any(),
        d0: any(),
        n1: any(),
        d1: any(),
    };
    kani::assume(valid(&at) && (at.d >= 1 || at.d1 >= 1));
    match at.step(max_n, max_d) {
        ControlFlow::Continue(next) => {
            assert!(valid(&next) && next.d1 >= 1 && next.d < at.d);
        }
        ControlFlow::Break((bn, bd)) => assert!(bn <= max_n && bd <= max_d && bd >= 1),
    }
}

/// A fraction that fits comes out exactly. The convergents always make up
/// the numbers given: `n1 * n + n0 * d` is the numerator, `d1 * n + d0 * d`
/// the denominator, as is plain where the expansion begins. So a step never
/// meets a limit, and at the end, with `d` zero, `n1/d1` is the fraction.
///
/// This is the numerator's half: whatever the denominators are, a step
/// keeps the numerator and does not stop because of its limit.
#[kani::proof]
fn rational_exact_numerator() {
    let (at, max_n, max_d) = any_expansion();
    let given = at.n1 * at.n + at.n0 * at.d;
    kani::assume(max_n >= given);
    match at.step(max_n, max_d) {
        ControlFlow::Continue(next) => assert_eq!(next.n1 * next.n + next.n0 * next.d, given),
        ControlFlow::Break(_) => assert!(at.step(u64::MAX, max_d).is_break()),
    }
}

/// The same for the denominator. Without limits only the end stops an
/// expansion, so with both halves nothing else stops one that fits.
#[kani::proof]
fn rational_exact_denominator() {
    let (at, max_n, max_d) = any_expansion();
    let given = at.d1 * at.n + at.d0 * at.d;
    kani::assume(max_d >= given);
    match at.step(max_n, max_d) {
        ControlFlow::Continue(next) => assert_eq!(next.d1 * next.n + next.d0 * next.d, given),
        ControlFlow::Break(_) => assert!(at.step(max_n, u64::MAX).is_break()),
    }
    assert!(at.step(u64::MAX, u64::MAX).is_continue());
}

/// At the end of the expansion the last convergent is the result.
#[kani::proof]
fn rational_ends_at_zero() {
    let at = Expansion {
        d: 0,
        ..any_expansion().0
    };
    let end = at.step(kani::any(), kani::any());
    assert_eq!(end.break_value(), Some((at.n1, at.d1)));
}

/// A place before the end, and limits that its convergents keep.
fn any_expansion() -> (Expansion, u64, u64) {
    let any = || u64::from(kani::any::<u8>() & 0x3f);
    let at = Expansion {
        n: any(),
        d: any(),
        n0: any(),
        d0: any(),
        n1: any(),
        d1: any(),
    };
    let (max_n, max_d) = (any(), any());
    kani::assume(at.d >= 1 && at.n0 <= max_n && at.d0 <= max_d);
    (at, max_n, max_d)
}

/// M and N round-trip through the register and the gate bits are kept.
#[kani::proof]
fn divider_fields() {
    let cur = ClockParams(kani::any());
    let (m, n): (u32, u32) = (kani::any(), kani::any());
    kani::assume(m < 1 << 15 && n < 1 << 15);
    let v = Divider { m, n }.apply(cur);
    assert_eq!(Divider::decode(v), Divider { m, n });
    assert_eq!(v.get(ClockParams::CLK_EN), cur.get(ClockParams::CLK_EN));
    assert_eq!(
        v.get(ClockParams::CLK_UPDATE),
        cur.get(ClockParams::CLK_UPDATE)
    );
}

/// The LTR value only touches REQ, SCALE and VALUE, reports a
/// requirement exactly when given one, and in one of the two scales.
#[kani::proof]
fn ltr_encoding() {
    let cur: u32 = kani::any();
    let us: Option<u32> = kani::any();
    let v = ltr_value(cur, us);
    assert_eq!(v & !0x8fff, cur & !0x8fff);
    match us {
        Some(x) if x < PM_QOS_LATENCY_ANY => {
            let scale = v & (0b11 << 10);
            assert!(scale == LPSS_PRIV_LTR_SCALE_1US || scale == LPSS_PRIV_LTR_SCALE_32US);
            let got = ltr_us(v).unwrap();
            assert!(got <= x);
            if x <= 0x3ff {
                assert_eq!(got, x);
            } else {
                assert!(x - got < 32 || got == 0x3ff << 5);
            }
        }
        _ => assert_eq!(v & (1 << 15), 0),
    }
}

/// Every type field decodes to a function or to nothing, and the three
/// known ones round-trip through `LPSS_PRIV_CAPS`.
#[kani::proof]
fn function_types() {
    let caps = Caps(kani::any());
    let t = caps.get(Caps::TYPE);
    match Function::from_type(t) {
        Some(Function::I2c) => assert_eq!(t, 0),
        Some(Function::Uart) => assert_eq!(t, 1),
        Some(Function::Spi) => assert_eq!(t, 2),
        None => assert!(t > 2),
    }
}
