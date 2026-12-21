//! CI node identity and frame bounds.
use super::{NodeInfo, SIZE, address};
#[kani::proof]
fn identity() {
    let v: u64 = kani::any();
    let n = NodeInfo::parse(v);
    assert_eq!(n.bits(), v & 0xffff_ffff_ffff);
    if let Some(b) = n.kind.bank() {
        assert!(b <= 5 && b != 4);
    }
    if n.kind.managed() {
        assert!(n.kind.bank().is_some());
    }
}
#[kani::proof]
fn frame() {
    let base: u64 = kani::any();
    let off: u32 = kani::any();
    if let Some(p) = address(base, off) {
        assert_eq!(u64::from(p), base + u64::from(off));
        assert_eq!(p & (SIZE - 1), 0);
        assert!(p.checked_add(SIZE - 1).is_some());
    }
}
