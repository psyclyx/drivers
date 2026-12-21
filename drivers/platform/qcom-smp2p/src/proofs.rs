//! Signal and offset proofs.
use crate::{
    Edges,
    wire::{MAX, SIZE, replace, value_offset},
};
#[kani::proof]
fn output_bits() {
    let (old, mask, value): (u32, u32, u32) = kani::any();
    let result = replace(old, mask, value);
    assert_eq!(result & mask, value & mask);
    assert_eq!(result & !mask, old & !mask);
}
#[kani::proof]
fn active_edges() {
    let e = Edges {
        rising: kani::any(),
        falling: kani::any(),
        enabled: kani::any(),
    };
    let (before, now): (u32, u32) = kani::any();
    let active = e.active(before, now, 0);
    assert_eq!(active & !e.enabled, 0);
    assert_eq!(active & now, (!before & now) & e.enabled & e.rising);
    assert_eq!(active & !now, (before & !now) & e.enabled & e.falling);
}
#[kani::proof]
fn offsets() {
    let index: u8 = kani::any();
    kani::assume(usize::from(index) < MAX);
    let offset = value_offset(index);
    assert!(offset >= 36 && offset + 4 <= SIZE && offset.is_multiple_of(4));
}
