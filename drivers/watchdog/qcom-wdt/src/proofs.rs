//! Warning and reset field invariants.
use crate::{Limits, Snapshot, regs::COUNT_MASK};
#[kani::proof]
fn status() {
    let status: u32 = kani::any();
    let control: u32 = kani::any();
    let limits = Limits {
        bark: kani::any(),
        bite: kani::any(),
    };
    let sample = Snapshot {
        control,
        status,
        limits,
    };
    assert!(sample.elapsed() <= COUNT_MASK);
    assert_eq!(sample.reset_cause(), status & 1 != 0);
    if sample.barking() {
        assert!(control & 1 != 0 && sample.elapsed() >= limits.bark);
    }
}
