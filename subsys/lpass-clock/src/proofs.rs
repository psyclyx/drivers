//! Set algebra and clock ordering.
use crate::{Clock, Mask};
#[kani::proof]
fn reconcile() {
    let old = Mask(kani::any());
    let next = Mask(kani::any());
    let on = old.additions(next);
    let off = old.removals(next);
    assert!(!on.intersects(off));
    assert_eq!(old.with(on).without(off), next);
    if old.valid() && next.valid() {
        assert!(old.with(on).valid());
    }
}
#[kani::proof]
fn dependencies() {
    let mask = Mask(kani::any());
    if mask.valid() {
        assert!(!mask.contains(Mask::TX_NPL) || mask.contains(Mask::TX));
        assert!(!mask.contains(Mask::RX_NPL) || mask.contains(Mask::RX));
        assert!(!mask.contains(Mask::VA_NPL) || mask.contains(Mask::VA));
        assert!(!mask.contains(Mask::WSA_NPL) || mask.contains(Mask::WSA));
        assert!(!mask.contains(Mask::BT_SWR_2X) || mask.contains(Mask::BT_SWR));
    }
}
#[kani::proof]
fn order() {
    let idx: u8 = kani::any();
    kani::assume(usize::from(idx) < Clock::ORDER.len());
    assert_eq!(Clock::ORDER[usize::from(idx)].mask(), Mask(1 << idx));
}
