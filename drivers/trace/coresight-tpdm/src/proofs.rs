//! Data set geometry and register boundaries.
use crate::{Bank, Caps, Continuous, Discrete, Lanes, Selector, wire};
#[kani::proof]
fn counters() {
    let caps = Caps::decode(kani::any(), kani::any(), kani::any());
    assert!((1..=32).contains(&caps.basic));
    assert!((1..=4).contains(&caps.tenure));
    let unit: u8 = kani::any();
    let metric: u16 = kani::any();
    if let Ok((bank, n, v)) = (Selector::Tenure { unit, metric }).encode(caps) {
        assert_eq!(bank, Bank::Tenure);
        assert_eq!(n, unit);
        assert_eq!(v & 2047, u32::from(metric));
        assert_eq!(v >> 11, u32::from(unit));
        assert_ne!(caps.mask(bank) & (1 << unit), 0);
    }
    if let Ok((bank, n, v)) = Selector::Basic(unit).encode(caps) {
        assert_eq!(v, u32::from(n));
        assert_ne!(caps.mask(bank) & (1 << n), 0);
    }
}
#[kani::proof]
fn mux() {
    let (multi, lane, high): (bool, u8, bool) = kani::any();
    if let Ok(sel) = wire::cmb_selector(multi, lane, high) {
        assert!(lane < 8 && (multi || lane == 0));
        assert_eq!(sel >> 1, u32::from(lane));
        assert_eq!(sel & 1, u32::from(high));
    }
}
#[kani::proof]
fn discrete() {
    let old: u32 = kani::any();
    let signals = Discrete {
        byte: kani::any(),
        cycle: kani::any(),
        performance: kani::any(),
        trigger_type: kani::any(),
        ..Discrete::default()
    };
    if let Ok(v) = signals.control(old) {
        assert_eq!(v & 1, 0);
        assert_eq!(v & !0x1e7f, old & !0x1e7f);
        assert_eq!(v >> 2 & 31, u32::from(signals.byte));
        assert_eq!(v >> 9 & 7, u32::from(signals.cycle));
    }
}
#[kani::proof]
fn continuous() {
    let old: u32 = kani::any();
    let lanes = Lanes {
        trigger: kani::any(),
        select: kani::any(),
    };
    let c = Continuous {
        cycle: kani::any(),
        trace_mode: kani::any(),
        lanes: Some(lanes),
        ..Continuous::default()
    };
    if let Ok(v) = c.control(old) {
        assert_eq!(v & 5, 0);
        assert_eq!(v >> 8 & 3, u32::from(c.cycle));
        assert_eq!(v >> 10 & 255, u32::from(lanes.select));
        assert_eq!(v >> 18 & 7, u32::from(lanes.trigger));
        assert_eq!(v & !0x001f_ff07, old & !0x001f_ff07);
    }
}
