//! Sink bit ordering and blink arithmetic.
use crate::wire::{bit, blink_pulse, mask};
#[kani::proof]
fn fields() {
    let sources: u8 = kani::any();
    let i: u8 = kani::any();
    if let Some(b) = bit(i) {
        assert_eq!(mask(sources) & b != 0, sources & (1 << i) != 0);
        assert_eq!(mask(1 << i), b);
    } else {
        assert!(i >= 3);
    }
    assert_eq!(mask(sources) & 31, 0);
}
#[kani::proof]
fn blink() {
    let on_ms: u32 = kani::any();
    let off_ms: u32 = kani::any();
    let p = blink_pulse(on_ms, off_ms);
    assert_eq!(p.duty_ns, u64::from(on_ms) * 1_000_000);
    assert!(p.period_ns < (1u64 << 53));
    assert_eq!(p.period_ns == 0, on_ms == 0 && off_ms == 0);
}
#[kani::proof]
fn blink_edges() {
    let ms: u32 = kani::any();
    let high = blink_pulse(ms, 0);
    let low = blink_pulse(0, ms);
    assert_eq!(high.period_ns, high.duty_ns);
    assert_eq!(high.period_ns, low.period_ns);
    assert_eq!(low.duty_ns, 0);
    assert_eq!(high.valid(), ms != 0);
    assert_eq!(low.valid(), ms != 0);
}
