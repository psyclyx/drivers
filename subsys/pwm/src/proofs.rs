//! Quantization bounds at every short period and duty.
use crate::Pulse;
#[kani::proof]
fn duty() {
    let period = u64::from(kani::any::<u8>());
    let duty = u64::from(kani::any::<u8>());
    let p = Pulse {
        period_ns: period,
        duty_ns: duty,
    };
    let count = u16::from(kani::any::<u8>());
    if let Some(v) = p.active(count) {
        assert!(duty <= period && v <= count);
        assert_eq!(v == count, duty == period);
    } else {
        assert!(duty > period || period == 0 || count == 0);
    }
}
