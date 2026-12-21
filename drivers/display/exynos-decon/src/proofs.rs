//! Window isolation, FIFO sizing and color expansion.
use crate::{
    ctrl::sram_word,
    mixer::{color_words, mux},
    timing::compressed_width,
};
#[kani::proof]
fn allocation() {
    let mask: u8 = kani::any();
    let slot: u8 = kani::any();
    kani::assume(slot < 8);
    let value = sram_word(mask);
    assert!(value & !0x1111_1111 == 0);
    assert!(((value >> (slot * 4)) & 1) == u32::from(mask >> slot & 1));
}
#[kani::proof]
fn channel_mapping() {
    let x: u8 = kani::any();
    let y: u8 = kani::any();
    if let (Some(a), Some(b)) = (mux(x), mux(y)) {
        assert!(a <= 14 && a != 7);
        assert!((a == b) == (x == y));
    }
}
#[kani::proof]
fn fifo() {
    let w: u16 = kani::any();
    let size = compressed_width(w);
    assert!(size * 3 >= u32::from(w) && size * 3 - u32::from(w) < 6);
    assert!(size & 1 == 0);
}
#[kani::proof]
fn color() {
    let pixel: u32 = kani::any();
    let (ar, gb) = color_words(pixel, true);
    assert!(ar & 0xff00_fc00 == 0 && gb & 0xfc00_fc00 == 0);
    assert!(ar >> 16 == pixel >> 24);
    assert!((gb & 1023) >> 2 == pixel & 255);
}

#[kani::proof]
fn smc_range() {
    use crate::quality::histogram::address;
    let base: u64 = kani::any();
    let n: usize = kani::any();
    let addr = address(base, n);
    let end = u128::from(base) + n as u128;
    assert_eq!(
        addr.is_some(),
        base % 4 == 0 && n != 0 && end <= 1u128 << 32
    );
    if let Some(pa) = addr {
        assert_eq!(u64::from(pa), base);
    }
}
#[kani::proof]
fn channel_pair() {
    let dqe: u8 = kani::any();
    let id: u8 = kani::any();
    let field = crate::quality::histogram::selector(dqe, id);
    assert_eq!(field >> 8, u32::from(dqe));
    assert_eq!(field as u8, id);
}
