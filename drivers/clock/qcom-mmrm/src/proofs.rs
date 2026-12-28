use crate::current::{hundredths, round};
/// Cutting a figure to hundredths loses less than one hundredth.
#[kani::proof]
fn hundredths_lose_little() {
    let raw: u32 = kani::any();
    let cut = hundredths(raw);
    assert!(cut <= u64::from(raw));
    assert!(u64::from(raw) - cut <= 656);
    assert_eq!(cut >> 16, u64::from(raw >> 16));
}
/// Rounding moves a figure by at most half a unit and one step.
#[kani::proof]
fn rounding() {
    let a: u64 = kani::any();
    kani::assume(a < 1 << 60);
    let near = round(a) << 16;
    assert!(near.abs_diff(a) <= 0x8001);
}
