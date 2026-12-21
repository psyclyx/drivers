//! Ring geometry and descriptor invariants.
use crate::{
    regs,
    wire::{self, Tre},
};
use hw::{BusAddr, Segment};
#[kani::proof]
fn index() {
    let low: u32 = kani::any();
    let base: u32 = kani::any();
    let n: u32 = kani::any();
    if let Some(i) = wire::index(low, base, n) {
        assert!(i < n);
        assert_eq!(base + i * 16, low);
    }
}
#[kani::proof]
fn descriptor() {
    let s = Segment::new(BusAddr(kani::any()), kani::any());
    if let Some(t) = Tre::buffer(s) {
        assert!(s.len > 0);
        assert!(s.end() > s.addr.0);
        assert_eq!(u64::from(t.0[0]) | (u64::from(t.0[1]) << 32), s.addr.0);
        assert_eq!(t.0[2] & 0xff_ffff, s.len);
        assert_eq!(t.0[3], 0x0010_0200);
    }
}
#[kani::proof]
fn spi_words() {
    let n: u32 = kani::any();
    let b: u8 = kani::any();
    if let Some(words) = wire::spi_words(n, b) {
        assert!((4..=32).contains(&b));
        assert!(words <= wire::MAX_LEN);
        if b.is_multiple_of(4) {
            assert_eq!(words * u32::from(b), n * 8);
        } else {
            assert_eq!(words * u32::from(b).div_ceil(8), n);
        }
    }
}
#[kani::proof]
fn instance() {
    let offset: usize = kani::any();
    let len: usize = kani::any();
    if let Some(base) = regs::instance(offset, kani::any(), len) {
        assert!(base + regs::BYTES <= len);
        assert_eq!(base % regs::BYTES, 0);
    }
}
