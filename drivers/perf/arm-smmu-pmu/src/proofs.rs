//! Counter layout and arithmetic.
use crate::{Layout, Stat, regs::STATISTICS_WINDOW, wire::MAX};

fn layout() -> Layout {
    let l = Layout::parse(kani::any());
    kani::assume(l.is_ok());
    l.unwrap()
}
/// Every counter of every group exists and has a bit.
#[kani::proof]
fn groups_fit() {
    let l = layout();
    let (group, n): (u8, u8) = (kani::any(), kani::any());
    kani::assume(group < l.groups && n < l.per_group());
    let index = group * l.per_group() + n;
    assert!(index < l.counters && usize::from(index) < MAX);
    assert_eq!(index / l.per_group(), group);
    assert!(l.present() >> index & 1 == 1);
}
/// A difference is exact if the counter wrapped at most once.
#[kani::proof]
fn delta_is_exact() {
    let l = layout();
    let (from, n): (u64, u64) = (kani::any(), kani::any());
    kani::assume(from <= l.mask() && n <= l.mask());
    assert_eq!(l.delta(from, from.wrapping_add(n) & l.mask()), n);
}
/// All statistics are in the window.
#[kani::proof]
fn statistics_fit() {
    let i: usize = kani::any();
    kani::assume(i < Stat::ALL.len());
    let s = Stat::ALL[i];
    assert!(s.index() < 21);
    assert_eq!(0x588 + s.index() * 4, 0x500 + s as usize);
    assert!(0x500 + s as usize + 4 <= STATISTICS_WINDOW);
}
