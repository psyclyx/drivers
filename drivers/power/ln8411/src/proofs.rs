use crate::{Mode, Ratio, Source, wire};
#[kani::proof]
fn limits() {
    let v: u32 = kani::any();
    if let Some(code) = wire::ovp(v) {
        assert!(code <= 31);
        assert_eq!(4_450_000 + u32::from(code) * 25_000, v);
    } else {
        assert!(v < 4_450_000 || v > 5_225_000 || v % 25_000 != 0)
    }
    if let Some(code) = wire::ocp(v) {
        assert!(code <= 15);
        assert_eq!(10_000_000 + u32::from(code) * 500_000, v);
    } else {
        assert!(v < 10_000_000 || v > 17_500_000 || v % 500_000 != 0)
    }
}
#[kani::proof]
fn modes() {
    let source = if kani::any() {
        Source::Usb
    } else {
        Source::Wireless
    };
    let ratio = if kani::any() { Ratio::Two } else { Ratio::Four };
    let f = Mode::Forward(source, ratio);
    assert_eq!(f.code(), u8::from(ratio.factor() == 2));
    assert_eq!(f.active() & 0xc3, 0xc0);
    assert_eq!(f.active() & 0x3c, 1 << (ratio.factor() + 1));
    assert_ne!(Mode::Reverse.code(), f.code());
}

#[kani::proof]
fn orderly_reduction() {
    let uv: u32 = kani::any();
    let min: u32 = kani::any();
    if let Some(next) = crate::direct::lower(uv, min) {
        assert!(next >= min && next < uv);
        assert_eq!(uv - next, 40_000);
    } else {
        assert!(uv < 40_000 || uv - 40_000 < min);
    }
}

#[kani::proof]
fn protection_caps() {
    let max_uv: u32 = kani::any();
    let max_ua: u32 = kani::any();
    let cycle = charger::Cycle {
        ratio: if kani::any() {
            charger::Ratio::Two
        } else {
            charger::Ratio::Four
        },
        pack_uv: 4_000_000,
        float_uv: 4_300_000,
        input_ua: 1_800_000,
        topoff_ua: 300_000,
    };
    let source = charger::Envelope {
        input: if kani::any() {
            charger::Input::Usb
        } else {
            charger::Input::Wireless
        },
        min_uv: 5_000_000,
        step_uv: 20_000,
        step_ua: 1_000,
        limits: charger::Limits {
            max_uv,
            max_ua,
            max_uw: 30_000_000,
        },
    };
    let (s, t) = crate::adapter::parts(source, cycle).unwrap();
    assert!(s.max_uv <= max_uv && s.max_uv < t.ratio.ovp_uv());
    assert!(s.max_ua <= max_ua && s.max_ua < t.ratio.ocp_ua());
}
