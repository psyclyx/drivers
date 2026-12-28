use crate::{Flags, Slice, edac, pmu, slice};

fn any_slice() -> Slice {
    Slice {
        usecase: kani::any(),
        id: kani::any(),
        kib: kani::any(),
        priority: kani::any(),
        bonus_ways: kani::any(),
        reserved_ways: kani::any(),
        mode: kani::any(),
        parent: kani::any(),
        flags: Flags(kani::any()),
    }
}
/// Fields stay in their places, whatever the table says.
#[kani::proof]
fn attributes() {
    let s = any_slice();
    let v = s.attr2();
    assert_eq!(v & !0x013f_7113, 0);
    assert_eq!((v >> 12) & 7, u32::from(s.priority & 7));
    assert_eq!(v & (1 << 24) != 0, s.parent.is_some());
    assert_eq!(v & (1 << 8) != 0, s.flags.contains(Flags::FIXED));
}
/// The banks together never get more than the slice has.
#[kani::proof]
fn capacity() {
    let s = any_slice();
    let banks: u8 = kani::any();
    kani::assume(banks >= 1 && banks <= 15);
    let lines = s.lines(banks);
    assert!(lines * u32::from(banks) * 64 <= u32::from(s.kib) * 1024);
}
#[kani::proof]
fn bits() {
    let id: u8 = kani::any();
    kani::assume(id < 64);
    let (word, mask) = slice::bit(id);
    assert!(word < 2 && mask.is_power_of_two());
    assert_eq!(word as u32 * 32 + mask.trailing_zeros(), u32::from(id));
}
#[kani::proof]
fn error_counts() {
    let (count, ways): (u32, u32) = kani::any();
    let (single, low) = edac::decode(count, ways, false);
    let (double, high) = edac::decode(count, ways, true);
    assert_eq!(u32::from(single), (count >> 16) & 0xff);
    assert_eq!(u32::from(double), count & 0x1f);
    assert_eq!(u32::from(low) | u32::from(high) << 16, ways);
}
#[kani::proof]
fn count_scale() {
    let raw: u32 = kani::any();
    assert!(pmu::scaled(raw) < 1 << 27);
    assert_eq!(pmu::scaled(raw), pmu::scaled(raw | 0xff00_0000));
}
