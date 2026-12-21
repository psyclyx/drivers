//! Transfer packing and filter safety.
use crate::{Curve, Precision, pair, tap};

#[kani::proof]
fn phase_selection() {
    let p = if kani::any() {
        Precision::Display
    } else {
        Precision::Compositor
    };
    let a: u32 = kani::any();
    let b: u32 = kani::any();
    kani::assume(a <= b);
    assert!(p.filter(a) <= p.filter(b));
    assert!(p.filter(b) < 7);
    assert!((p.filter(a) == 0) == (a <= p.one()));
}

#[kani::proof]
fn halves_are_independent() {
    let a: u16 = kani::any();
    let b: u16 = kani::any();
    let packed = pair(a, b);
    assert!(packed as u16 == a);
    assert!(packed >> 16 == u32::from(b));
}

#[kani::proof]
fn signed_tap() {
    let v: i16 = kani::any();
    assert!(tap(v) <= 2047);
    kani::assume((-1024..=1023).contains(&v));
    assert!((((tap(v) << 21) as i32) >> 21) == i32::from(v));
}
#[kani::proof]
#[kani::unwind(4)]
fn limits_accept_both_axes_exactly() {
    let [a, b, x, y]: [u16; 4] = kani::any();
    let c = Curve {
        x: [0, a],
        y: [b, 0],
    };
    assert!(c.fits(x, y) == (a <= x && b <= y));
}
