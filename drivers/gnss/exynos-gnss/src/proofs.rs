//! Allocation and alignment invariants.
use crate::{
    BLOCK, MAX_TX, padded,
    queue::{MAX_DEPTH, dimensions},
};

#[kani::proof]
fn wire_size() {
    let n: usize = kani::any();
    if let Some(bytes) = padded(n) {
        assert!(n > 0 && n <= bytes && bytes <= MAX_TX && bytes - n < 4);
        assert_eq!(bytes & 3, 0);
    } else {
        assert!(n == 0 || n > MAX_TX);
    }
}
#[kani::proof]
fn queue_slots() {
    let tx: usize = kani::any();
    let rx: u16 = kani::any();
    let slots: u16 = kani::any();
    let slots = usize::from(slots);
    if let Some(stride) = dimensions(tx, usize::from(rx), slots) {
        assert!(stride >= BLOCK && stride >= padded(tx).unwrap());
        assert!(slots > 0 && slots <= MAX_DEPTH);
        assert!(slots * stride <= usize::from(rx));
    }
}
