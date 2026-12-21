//! Flash current and duration encodings.
use crate::{Current, Mode, Resolution, Thermal};
#[kani::proof]
fn current() {
    let ua: u32 = kani::any();
    let res = Resolution::decode(kani::any());
    if let Some(c) = Current::select(ua, res) {
        assert!(c.code <= 127);
        assert!(c.ua() <= ua);
        assert!(ua - c.ua() < c.resolution.ua());
        if ua <= 20_000 {
            assert_eq!(c.resolution, Resolution::Ua5000);
        }
    } else {
        assert!(ua < 5_000 || ua > 1_600_000);
    }
}
#[kani::proof]
fn pulse() {
    let ms: u16 = kani::any();
    if let Some(v) = Mode::Flash(ms).timer() {
        assert!(v & 0x80 != 0);
        assert_eq!((u16::from(v & 0x7f) + 1) * 10, ms);
    }
}
#[kani::proof]
fn thermal() {
    let mask: u8 = kani::any();
    let bit: u8 = kani::any();
    assert!(Thermal::LINUX.limit(mask | bit) <= Thermal::LINUX.limit(mask));
}
