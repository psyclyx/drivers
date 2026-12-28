//! Voltage and FIFO bounds.
use crate::wire::{Drive, FIFO, MAX_TOTAL_MV, refill};
/// Voltage and headroom never exceed the stage, and the request is never
/// raised.
#[kani::proof]
fn drive() {
    let (mv, ohm): (u16, u8) = kani::any();
    kani::assume(mv <= 10_000);
    let got = Drive::new(mv, ohm);
    assert!(got.mv <= mv && got.mv + got.headroom_mv <= MAX_TOTAL_MV);
    assert!(got.headroom_mv >= 500 && got.headroom_mv <= 1500);
}
/// A refill fits, and stays aligned until the last samples.
#[kani::proof]
fn aligned() {
    let left: usize = kani::any();
    let space: u16 = kani::any();
    kani::assume(space <= FIFO);
    let count = refill(left, space);
    assert!(count <= left && count <= usize::from(space));
    assert!(count == left || count % 4 == 0);
    assert!(count != 0 || left == 0 || space < 4);
}
