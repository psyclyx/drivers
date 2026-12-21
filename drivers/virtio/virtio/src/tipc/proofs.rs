//! Variable resource lengths and shared queue allocation.
use super::table::{Ring, extent};
#[kani::proof]
fn extent_no_wrap() {
    let off: usize = kani::any();
    let bytes: usize = kani::any();
    let len: usize = kani::any();
    assert_eq!(
        extent(off, bytes, len),
        off.checked_add(bytes).is_some_and(|end| end <= len)
    );
}
#[kani::proof]
fn page_rounding() {
    let ring = Ring {
        count: kani::any(),
        align: kani::any(),
        notify: 0,
    };
    if let Some(bytes) = ring.bytes() {
        assert!(ring.count.is_power_of_two() && ring.count <= 32768);
        assert!(ring.align.is_power_of_two() && ring.align >= 4);
        let layout = crate::ring::layout::SplitLayout::new(ring.count, ring.align as usize);
        assert!(layout.total <= bytes);
        assert!(bytes - layout.total < 4096);
        assert_eq!(bytes & 4095, 0);
        assert!(bytes <= u32::MAX as usize);
    }
}
