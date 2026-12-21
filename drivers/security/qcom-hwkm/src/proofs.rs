//! Layout bounds, access masks and operation headers.
use crate::wire::{Header, MAX_SLOTS, access, physical};
#[kani::proof]
fn header() {
    let value: u32 = kani::any();
    if let Some(h) = Header::parse(value) {
        assert_eq!(h.pack(), Some(value));
        assert!(h.context <= 31 && h.length <= 31);
    }
}
#[kani::proof]
fn pairs() {
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    if let Some(start) = physical(a) {
        assert!(start >= 10 && start + 1 < 140);
        assert_eq!(start & 1, 0);
        if let Some(next) = physical(b)
            && b > a
        {
            assert!(start + 1 < next);
        }
    } else {
        assert!(a >= MAX_SLOTS);
    }
}
#[kani::proof]
fn bank_access() {
    let slot: u8 = kani::any();
    let pairs: u8 = kani::any();
    kani::assume(slot < 160 && pairs <= MAX_SLOTS);
    let mask = access(pairs, usize::from(slot / 32));
    let needed = slot >= 10 && slot < 10 + 2 * pairs || matches!(slot, 140 | 141 | 146);
    assert_eq!(mask & (1 << (slot % 32)) != 0, needed);
}
