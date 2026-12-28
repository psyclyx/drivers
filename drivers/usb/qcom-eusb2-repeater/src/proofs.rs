//! Accepted tuning pairs.
use crate::{
    Tune,
    wire::{FIRST, MASKS},
};
/// Only the twelve tuning registers are reachable, and only inside their
/// fields.
#[kani::proof]
fn tune_fields() {
    let (register, value): (u8, u8) = kani::any();
    let index = register.wrapping_sub(FIRST);
    let valid = index < 12 && value & !MASKS[usize::from(index % 12)] == 0;
    match Tune::new(register, value) {
        Ok(t) => assert!(valid && t.register() == register && t.value() == value),
        Err(_) => assert!(!valid),
    }
}
/// Device tree cells wider than a byte are never truncated.
#[kani::proof]
fn cells() {
    let cells: [u32; 2] = kani::any();
    if let Ok(t) = Tune::from_cells(cells) {
        assert_eq!([u32::from(t.value()), u32::from(t.register())], cells);
    }
}
