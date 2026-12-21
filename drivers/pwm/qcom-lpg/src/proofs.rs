//! Register encoding and duty bounds.
use crate::Clock;
#[kani::proof]
fn clock_fields() {
    let kind = kani::any();
    let size: u8 = kani::any();
    let divisor: u8 = kani::any();
    if let Some(clock) = Clock::decode(kind, size, divisor) {
        let [sel, freq] = clock.encode(kind);
        assert_eq!(sel, size & (Clock::size_mask(kind) | 3));
        assert_eq!(freq, divisor & 0x67);
        assert!((3333..=384_000_000_000).contains(&clock.period_ns()));
    } else {
        assert_eq!(size & 3, 0);
    }
}
#[kani::proof]
fn lut_duty() {
    let size: u8 = kani::any();
    let clock = Clock::decode(0, size | 1, 0).unwrap();
    let percent: u8 = kani::any();
    if let Ok(v) = clock.entry(percent) {
        assert!(percent <= 100);
        assert!(v < 1 << clock.bits());
        if percent == 100 {
            assert_eq!(v, (1 << clock.bits()) - 1);
        }
    } else {
        assert!(percent > 100);
    }
}
