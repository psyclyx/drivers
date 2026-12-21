//! Per-destination credit safety.
use crate::flow::{HIGH, LOW, next};
#[kani::proof]
fn credit() {
    let p: u8 = kani::any();
    if let Some((q, confirm)) = next(p) {
        assert!(q == p + 1 && q <= HIGH && confirm == (q == LOW));
    } else {
        assert!(p >= HIGH)
    }
}
