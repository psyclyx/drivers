//! TI SNVSA52E current, timeout, mode and flag invariants.
use crate::{Budget, Flags, Limits, Plan, Request, Settings, Strobe, Variant};

fn chip() -> Variant {
    if kani::any() {
        Variant::Tt
    } else {
        Variant::Base
    }
}

#[kani::proof]
fn hardware_timeout_round_trip() {
    let v = chip();
    let raw: u8 = kani::any();
    let ms = v.timeout_ms(raw);
    assert_eq!(v.timeout_code(ms), Some(raw & 0x0f));
    assert!((10..=1600).contains(&ms));
}

#[kani::proof]
fn no_intermediate_duration_is_accepted() {
    let v = chip();
    let ms: u16 = kani::any();
    if let Some(code) = v.timeout_code(ms) {
        assert!(code < 16);
        assert_eq!(v.timeout_ms(code), ms);
    }
}

#[kani::proof]
fn all_brightness_codes_round_trip() {
    let v = chip();
    let raw: u8 = kani::any();
    let torch: bool = kani::any();
    let ua = v.current_ua(torch, raw);
    assert_eq!(v.current_code(torch, ua), Some(raw & 0x7f));
    assert!(ua > 0 && ua <= 1_500_000);
}

#[kani::proof]
fn diagnostic_bits_are_disjoint() {
    let lo: u8 = kani::any();
    let hi: u8 = kani::any();
    let raw = Flags::decode(lo, hi);
    assert_eq!(raw.0, u16::from_le_bytes([lo, hi]) & 0x1fff);
    assert_eq!(raw.faults().0, raw.0 & 0x1b7e);
}

#[kani::proof]
#[kani::unwind(4)]
fn independent_channels_and_exact_watchdog() {
    let v = chip();
    let a: bool = kani::any();
    let b: bool = kani::any();
    kani::assume(a || b);
    let budget = Budget {
        channel_ua: [400_000; 2],
        total_ua: 800_000,
    };
    let limits = Limits {
        torch: budget,
        flash: budget,
        timeout_ms: 400,
    };
    let strobe = if kani::any() {
        Strobe::Edge
    } else {
        Strobe::Software
    };
    let req = Request::Flash {
        ua: [if a { 120_000 } else { 0 }, if b { 210_000 } else { 0 }],
        timeout_ms: 80,
        strobe,
    };
    let p = Plan::new(v, Settings::default(), limits, req).unwrap();
    assert_eq!(p.enable & 3, u8::from(a) | u8::from(b) << 1);
    assert!(p.flash[0] < 128 && p.flash[1] < 128);
    assert_eq!(v.timeout_ms(p.timing), 80);
    assert_eq!(
        p.enable & 0x0c,
        if strobe == Strobe::Software { 0x0c } else { 0 }
    );
}
