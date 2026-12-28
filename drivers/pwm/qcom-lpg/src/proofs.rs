//! Register encoding and duty bounds.
use crate::Clock;
#[kani::proof]
fn clock_fields() {
    let kind = kani::any();
    let size: u8 = kani::any();
    let divisor: u8 = kani::any();
    if let Some(clock) = Clock::decode(kind, size, divisor) {
        let [sel, freq] = clock.encode(kind);
        assert_eq!(
            sel,
            size & (Clock::size_mask(kind) | Clock::source_mask(kind))
        );
        assert_eq!(freq, divisor & 0x67);
    } else {
        let source = size & Clock::source_mask(kind);
        assert!(source == 0 || source > 4);
    }
}
#[kani::proof]
fn lut_duty() {
    let size: u8 = kani::any();
    let kind = if kani::any() {
        crate::regs::SUBTYPE_HI_RES
    } else {
        0
    };
    let clock = Clock::decode(kind, size & 0xf8 | 1, 0).unwrap();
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
/// Firmware patterns stay inside the table page and never have a zero step.
#[kani::proof]
#[kani::unwind(6)]
fn firmware_ramp() {
    let data = [kani::any(), kani::any(), kani::any(), kani::any()];
    let len: usize = kani::any();
    kani::assume(len <= data.len());
    let low: u8 = kani::any();
    let pattern = pwm::Pattern {
        percent: &data[..len],
        step_ms: kani::any(),
        pause_low: kani::any(),
        pause_high: kani::any(),
        descending: kani::any(),
        repeat: kani::any(),
        alternate: kani::any(),
    };
    if let Ok(ramp) = crate::Ramp::firmware(low, pattern) {
        assert!(ramp.low < ramp.high && ramp.high < 122);
        assert!(ramp.pace() > 0 && u32::from(ramp.pace()) * 7800 <= u32::from(ramp.step_ms) * 1000);
        assert!(ramp.pause_low > 0 && ramp.pause_high > 0);
        assert!(!pattern.descending && !pattern.alternate);
    }
}
