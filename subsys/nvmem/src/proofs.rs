//! Cell geometry including the ninth byte and offset overflow.
use crate::{Cell, MAX_BYTES};
#[kani::proof]
fn size() {
    let offset: u32 = kani::any();
    let bytes: u32 = kani::any();
    let bit: u32 = kani::any();
    let width: u8 = kani::any();
    if let Some(c) = Cell::bits(offset, bytes, bit, width) {
        assert!((1..=64).contains(&c.width()));
        assert!((1..=MAX_BYTES).contains(&c.size()));
        assert!(c.offset() >= offset);
        assert!(u64::from(c.offset()) + c.size() as u64 <= u64::from(offset) + u64::from(bytes));
        assert!(c.offset().checked_add((c.size() - 1) as u32).is_some());
    }
}
#[kani::proof]
fn extract() {
    let value: u128 = kani::any();
    let first: u8 = kani::any();
    let width: u8 = kani::any();
    kani::assume(first < 8 && width > 0 && width <= 64);
    let cell = Cell::bits(0, 9, u32::from(first), width).unwrap();
    let got = cell.unpack(value);
    let mask = (1u128 << width) - 1;
    assert_eq!(u128::from(got), (value >> first) & mask);
}

#[kani::proof]
fn insert() {
    let raw: u128 = kani::any();
    let value: u64 = kani::any();
    let first: u8 = kani::any();
    let width: u8 = kani::any();
    kani::assume(first < 8 && width > 0 && width <= 64);
    let c = Cell::bits(0, 9, u32::from(first), width).unwrap();
    let mask = (1u128 << width) - 1;
    assert_eq!(c.fits(value), u128::from(value) <= mask);
    let changed = c.replace(raw, value);
    assert_eq!(c.unpack(changed), value & mask as u64);
    assert_eq!((raw ^ changed) & !(mask << first), 0);
}

#[kani::proof]
fn span_translation() {
    let start: u32 = kani::any();
    let local: u32 = kani::any();
    let count: u32 = kani::any();
    let address: u32 = kani::any();
    let bytes: usize = kani::any();
    if let Some(span) = crate::Span::new(start, local, count) {
        if let Some(mapped) = span.map(address, bytes) {
            assert!(address >= start && mapped >= local);
            assert_eq!(mapped - local, address - start);
            assert!(u128::from(mapped) + bytes as u128 <= u128::from(local) + u128::from(count));
            assert!(u128::from(mapped) + bytes as u128 <= u128::from(u32::MAX) + 1);
        }
    }
}
