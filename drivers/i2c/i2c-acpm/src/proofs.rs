//! Command fields, range checks and bulk packing.
use crate::wire;
#[kani::proof]
fn route() {
    let ch: u8 = kani::any();
    let bank: u8 = kani::any();
    let reg: u8 = kani::any();
    let r = wire::route(ch, bank, reg);
    assert_eq!(r.is_ok(), ch < 16 && bank < 16);
    if let Ok(w) = r {
        assert_eq!(w >> 12, u32::from(ch));
        assert_eq!((w >> 8) & 15, u32::from(bank));
        assert_eq!(w as u8, reg);
    }
}
#[kani::proof]
fn page() {
    let reg: u8 = kani::any();
    let len: usize = kani::any();
    if wire::check(reg, len).is_ok() {
        assert!(len > 0 && usize::from(reg) + len <= 256);
    }
}
#[kani::proof]
#[kani::unwind(10)]
fn bytes() {
    let data: [u8; 8] = kani::any();
    let i: usize = kani::any();
    kani::assume(i < 8);
    let words = wire::payload(&data).unwrap();
    assert_eq!(wire::value(words, i), Some(data[i]));
}
