//! Clock and FIFO length properties.
use crate::wire;
#[kani::proof]
fn masks() {
    let old: u32 = kani::any();
    assert_eq!(wire::enable(old) ^ old, (!old) & 2);
    assert_eq!(wire::clocks(old) & 0xffff, 0xdddd);
    assert_eq!(wire::clocks(old) >> 16, old >> 16);
}
#[kani::proof]
fn length() {
    let n: usize = kani::any();
    let size = wire::whole(n);
    assert!(size <= n && n - size <= 3);
    assert_eq!(size % 4, 0);
}
