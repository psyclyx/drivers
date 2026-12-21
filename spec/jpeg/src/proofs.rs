//! Symbolic bounds for JPEG coefficients, tables and geometry.
use crate::{
    Frame, Sampling, scaled,
    scan::{amplitude, extend},
    tables::next_level,
};

#[kani::proof]
fn signed_difference() {
    let a: i16 = kani::any();
    let b: i16 = kani::any();
    kani::assume((-1024..=1023).contains(&a));
    kani::assume((-1024..=1023).contains(&b));
    let (n, v) = amplitude(a - b);
    assert!(n <= 11 && v < (1 << n));
    assert_eq!(extend(n, v) + b, a);
}

#[kani::proof]
fn magnitude_categories() {
    let n: u8 = kani::any();
    kani::assume(n <= 10);
    let v: u16 = kani::any();
    kani::assume(v < (1 << n));
    let coefficient = extend(n, v);
    assert!(coefficient.unsigned_abs() <= 1023);
    assert_eq!(amplitude(coefficient), (n, v));
}

#[kani::proof]
fn legal_quantization() {
    let q: u8 = kani::any();
    let base: u8 = kani::any();
    let r = scaled(base, q);
    assert_eq!(r.is_ok(), q >= 1 && q <= 100 && base > 0);
    if let Ok(value) = r {
        assert!(value >= 1);
        if q == 50 {
            assert_eq!(value, base);
        }
        if q == 100 {
            assert_eq!(value, 1);
        }
    }
}

#[kani::proof]
fn keep_marker_prefix_free() {
    let n: u32 = kani::any();
    kani::assume(n > 0 && n <= 32768);
    let count: u8 = kani::any();
    let step = next_level(n, count);
    assert_eq!(step.is_some(), u32::from(count) < 2 * n);
    if let Some(left) = step {
        assert!(left >= 1 && left <= 65536);
        assert_eq!(left + u32::from(count), n * 2);
    }
}

#[kani::proof]
fn mcu_geometry() {
    let Some(s) = Sampling::from_factors(kani::any(), kani::any()) else {
        return;
    };
    let w: u16 = kani::any();
    let h: u16 = kani::any();
    kani::assume(w > 0 && h > 0);
    let f = Frame::new(w, h, s);
    let (x, y) = f.grid();
    let (sx, sy) = s.factors();
    assert!(s.blocks() <= 6 && x > 0 && y > 0);
    let px = u32::from(x) * 8 * u32::from(sx);
    let py = u32::from(y) * 8 * u32::from(sy);
    assert!(px >= u32::from(w) && px <= 65536);
    assert!(py >= u32::from(h) && py <= 65536);
    assert!(f.mcus() <= 8192 * 8192);
    assert_eq!(s.packed(), sx << 4 | sy);
}

#[kani::proof]
fn restart_bound() {
    let mut f = Frame::new(kani::any(), kani::any(), Sampling::Y420);
    f.restart = kani::any();
    assert!(f.restarts() <= f.mcus());
    assert!(f.scan_bound() <= 43_000_000_000);
}
