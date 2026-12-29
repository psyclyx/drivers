//! DSP tag and aperture bounds.
use crate::Window;
#[kani::proof]
fn audio_bounds() {
    let base: u32 = kani::any();
    let bytes: u64 = kani::any();
    let sid: u32 = kani::any();
    let mask: u32 = kani::any();
    if let Ok(w) = Window::audio(base, bytes, sid, mask) {
        assert!(bytes > 0 && w.end() <= 1 << 32);
        assert_eq!(w.tag(), sid & mask);
        let addr = w.address(base, bytes).unwrap();
        assert_eq!(addr.0 >> 32, u64::from(sid & mask));
        assert_eq!(addr.0 as u32, base);
        assert_eq!((addr.0 + bytes - 1) >> 32, addr.0 >> 32);
    }
}
#[kani::proof]
fn low_word_and_mask() {
    let sid: u32 = kani::any();
    let base: u32 = kani::any();
    let bytes: u64 = kani::any();
    let w = Window::fastrpc(0, 1 << 32, sid).unwrap();
    assert_eq!(w.tag(), sid % 16);
    let address = w.address(base, bytes);
    assert_eq!(
        address.is_ok(),
        bytes > 0 && bytes <= (1u64 << 32) - u64::from(base)
    );
    if let Ok(a) = address {
        assert_eq!(a.0, u64::from(base) + (u64::from(sid & 15) << 32));
    }
}
#[kani::proof]
fn wide_bank() {
    let bank: u8 = kani::any();
    let base: u32 = kani::any();
    let bytes: u64 = kani::any();
    let w = Window::fastrpc_wide(0, 1 << 32, bank).unwrap();
    if let Ok(a) = w.address(base, bytes) {
        assert_eq!(a.0, u64::from(bank) << 56 | u64::from(base));
        assert_eq!((a.0 + (bytes - 1)) >> 32, u64::from(bank) << 24);
    }
}
#[kani::proof]
fn subrange() {
    let base: u32 = kani::any();
    let bytes: u64 = kani::any();
    let iova: u32 = kani::any();
    let len: u64 = kani::any();
    if let Ok(w) = Window::fastrpc(base, bytes, kani::any()) {
        let fits = u64::from(iova)
            .checked_add(len)
            .is_some_and(|e| e <= w.end());
        assert_eq!(
            w.address(iova, len).is_ok(),
            iova >= base && len != 0 && fits
        );
    }
}

#[kani::proof]
fn physical_ranges() {
    use hw::{BusAddr, Segment};
    let start: u64 = kani::any();
    let len: u32 = kani::any();
    let segment = Segment::new(BusAddr(start), len);
    if crate::mapping::checked(segment, 4096).is_ok() {
        assert_eq!(start & 4095, 0);
        assert_eq!(len & 4095, 0);
        assert!(segment.end() > start);
        assert_eq!(segment.end() & 4095, 0);
    }
}
#[kani::proof]
fn alias_intersection() {
    use crate::mapping::{checked, overlaps};
    use hw::{BusAddr, Segment};
    let a = Segment::new(BusAddr(kani::any()), kani::any());
    let b = Segment::new(BusAddr(kani::any()), kani::any());
    if checked(a, 4096).is_ok() && checked(b, 4096).is_ok() {
        assert_eq!(overlaps(a, b), overlaps(b, a));
        if overlaps(a, b) {
            assert!(a.addr.0.max(b.addr.0) < a.end().min(b.end()));
        } else {
            assert!(a.end() <= b.addr.0 || b.end() <= a.addr.0);
        }
    }
}
