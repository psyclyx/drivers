//! Parity distance and reflected checksum invariants.
use super::{Crc, ecc24, ecc26, repair26};

#[kani::proof]
#[kani::unwind(10)]
fn crc_step_is_serial() {
    let original: u16 = kani::any();
    let byte: u8 = kani::any();
    let mut slow = original ^ u16::from(byte);
    for _ in 0..8 {
        slow = (slow >> 1) ^ if slow & 1 != 0 { 0x8408 } else { 0 };
    }
    assert_eq!(Crc(original).byte(byte).value(), slow);
}

#[kani::proof]
#[kani::unwind(8)]
fn one_header_error_is_repaired() {
    let raw: u32 = kani::any();
    let bit: u8 = kani::any();
    kani::assume(bit < 32);
    let valid = (raw & !0x3f00_0000) | (u32::from(ecc26(raw)) << 24);
    let (fixed, recovery) = repair26(valid ^ (1 << bit)).unwrap();
    assert_eq!(fixed, valid);
    assert_eq!(recovery, Some(bit));
}

#[kani::proof]
#[kani::unwind(8)]
fn two_header_errors_are_rejected() {
    let i: u8 = kani::any();
    let j: u8 = kani::any();
    kani::assume(i < j && j < 32);
    // The syndrome is linear. Every valid packet has syndrome zero.
    assert!(repair26((1 << i) | (1 << j)).is_err());
}

#[kani::proof]
#[kani::unwind(8)]
fn display_parity_does_not_depend_on_upper_byte() {
    let data: u32 = kani::any();
    let bit: u8 = kani::any();
    kani::assume(bit < 24);
    assert_eq!(ecc24(data), ecc26(data & 0x00ff_ffff));
    assert_ne!(ecc24(data), ecc24(data ^ (1 << bit)));
}
