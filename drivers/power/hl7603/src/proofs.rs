//! Setpoint and status invariants.
use crate::{CurrentLimit, Output, Path, Switching};

#[kani::proof]
fn output_codes_round_trip_inside_the_range() {
    let mv: u16 = kani::any();
    if let Ok(v) = Output::exact(mv) {
        assert_eq!(v.millivolts(), mv);
        assert!(v.code() <= 0x1f && (2850..=4400).contains(&mv));
        assert_eq!(Output::decode(v.code()), v);
    }
    assert!(Output::exact(Output::decode(kani::any()).millivolts()).is_ok());
}
#[kani::proof]
fn current_codes_round_trip_inside_the_range() {
    let ma: u16 = kani::any();
    if let Ok(v) = CurrentLimit::exact(ma) {
        assert_eq!(v.milliamps(), ma);
        assert!(v.code() <= 9 && (4000..=8500).contains(&ma));
    }
}
#[kani::proof]
fn only_the_two_healthy_patterns_are_not_faults() {
    let v: u8 = kani::any();
    let healthy = v & 2 == 0 && v != 0xff;
    assert_eq!(!matches!(Path::decode(v), Path::Fault(_)), healthy);
    assert_eq!(Switching::ForcedPwm.encode(v) & 0xfe, v & 0xfe);
}
