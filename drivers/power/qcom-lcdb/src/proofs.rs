//! Piecewise DAC invariants.
use crate::{
    Outputs,
    wire::{STEP, bias_uv, output},
};
#[kani::proof]
fn selector_round_trip() {
    let code = kani::any::<u8>() & 31;
    let uv = bias_uv(code);
    assert_eq!(output(uv, uv).unwrap().selector, code as u16);
}
#[kani::proof]
fn bounded_steps() {
    let a = bias_uv(kani::any());
    let b = bias_uv(kani::any());
    let next = Outputs { ldo: a, ncp: b }
        .step(Outputs { ldo: b, ncp: a })
        .unwrap();
    assert!(next.ldo.abs_diff(a) <= STEP && next.ncp.abs_diff(b) <= STEP);
    if a != b {
        assert!(next.ldo.abs_diff(b) < a.abs_diff(b));
        assert!(next.ncp.abs_diff(a) < a.abs_diff(b));
    }
}
