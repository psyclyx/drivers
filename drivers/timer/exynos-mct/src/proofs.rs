//! Comparator bounds and aperture proof.
use crate::{
    regs::{EXYNOS_MCT_DIVCHG_ACK, EXYNOS_MCT_INT_CSTAT, MCT_NR_COMPS, STRIDE},
    wire::{period, required_span},
};
#[kani::proof]
fn aperture() {
    let owned: u16 = kani::any();
    let i: usize = kani::any();
    kani::assume(i < MCT_NR_COMPS);
    if let Some(span) = required_span(owned) {
        assert!(owned >> MCT_NR_COMPS == 0);
        assert!(span >= EXYNOS_MCT_DIVCHG_ACK.offset + 4);
        if owned & (1 << i) != 0 {
            assert!(span >= EXYNOS_MCT_INT_CSTAT.at(i, STRIDE).offset + 4);
        }
    } else {
        assert!(owned > 0xfff);
    }
}
#[kani::proof]
fn limits() {
    let n: u32 = kani::any();
    assert_eq!(period(n).is_ok(), (15..=0x7fff_ffff).contains(&n));
}
