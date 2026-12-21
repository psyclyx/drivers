//! Geometry and cursor proofs.
use crate::{directory::extent, image::parameter_size, port::advance};
#[kani::proof]
fn ring_cursor() {
    let (size, pos, n): (u32, u32, u32) = kani::any();
    kani::assume(size > 0 && pos < size && n <= size);
    let next = advance(pos, n, size);
    assert!(next < size);
    let sum = u64::from(pos) + u64::from(n);
    assert!(sum == u64::from(next) || sum == u64::from(next) + u64::from(size));
}
#[kani::proof]
fn checked_extent() {
    let (offset, size, count, capacity): (usize, u32, u32, usize) = kani::any();
    if let Some(end) = extent(offset, size, count, capacity) {
        assert!(offset <= end && end <= capacity);
        assert!(end - offset == size as usize * count as usize);
    }
}
#[kani::proof]
fn boot_parameters() {
    let n: usize = kani::any();
    if let Ok(len) = parameter_size(n) {
        assert!(len <= u32::MAX as usize);
        assert_eq!(len, 12 + 12 * n);
    }
}

#[kani::proof]
#[kani::unwind(5)]
fn heaps_do_not_alias() {
    use crate::heap::{Area, Layout, Sizes};
    let base = hw::BusAddr(kani::any());
    let remote: u32 = kani::any();
    let bytes: usize = kani::any();
    let sizes = Sizes {
        sensor: kani::any(),
        playback: kani::any(),
        capture: kani::any(),
    };
    if let Ok(layout) = Layout::new(base, bytes, remote, sizes) {
        let rx = layout.window(Area::Capture);
        let tx = layout.window(Area::Playback);
        let sensor = layout.window(Area::Sensor);
        assert!(layout.prefix() >= crate::directory::CONTROL);
        assert_eq!(rx.offset, layout.prefix());
        assert_eq!(rx.buffer.end(), tx.buffer.addr.0);
        assert_eq!(tx.buffer.end(), sensor.buffer.addr.0);
        assert_eq!(sensor.buffer.end(), base.0 + bytes as u64);
        assert_eq!(rx.address + sizes.capture, tx.address);
        assert_eq!(tx.address + sizes.playback, sensor.address);
        assert!(u64::from(sensor.address) + u64::from(sizes.sensor) <= 1 << 32);
    }
}
#[kani::proof]
#[kani::unwind(5)]
fn heap_geometry_rejects_partial_pages_and_address_overflow() {
    use crate::heap::{Layout, PAGE, Sizes};
    let len: usize = kani::any();
    let base = hw::BusAddr(kani::any());
    let remote: u32 = kani::any();
    if let Ok(layout) = Layout::new(base, len, remote, Sizes::LINUX) {
        assert!(base.is_aligned(u64::from(PAGE)));
        assert!(remote.is_multiple_of(PAGE));
        assert!(layout.prefix().is_multiple_of(PAGE as usize));
        assert!(base.0.checked_add(len as u64).is_some());
        assert!((len as u64) + u64::from(remote) <= 1 << 32);
    }
}
