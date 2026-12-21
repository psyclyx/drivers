//! Checked SMEM geometry.
use crate::heap::{forward, padded};
#[kani::proof]
fn aligned_length() {
    let size: usize = kani::any();
    if let Ok(n) = padded(size) {
        assert!(size > 0 && size <= n as usize);
        assert!(n as usize - size < 8);
        assert!(n.is_multiple_of(8));
    } else {
        assert!(size == 0 || size > 0xffff_fff8);
    }
}
#[kani::proof]
fn forward_entry() {
    let (addr, pad, size, limit): (usize, u16, u32, usize) = kani::any();
    if let Some((start, end)) = forward(addr, pad, size, limit) {
        assert!(start > addr && end > start && end <= limit);
        assert_eq!(end - start, size as usize);
        assert_eq!(start - addr, 16 + usize::from(pad));
    }
}
