//! Counter selection, load and constraint bounds.
use crate::{
    Counts, Delay, Limits,
    governor::{bounded, load},
    wire::{covers, select},
};
#[kani::proof]
fn rollover() {
    let first = Counts {
        ccnt: kani::any(),
        pmcnt0: kani::any(),
        pmcnt1: kani::any(),
    };
    let last = Counts {
        ccnt: kani::any(),
        pmcnt0: kani::any(),
        pmcnt1: kani::any(),
    };
    let d = last.since(first);
    assert_eq!(first.ccnt.wrapping_add(d.ccnt), last.ccnt);
    assert_eq!(first.pmcnt0.wrapping_add(d.pmcnt0), last.pmcnt0);
    assert_eq!(first.pmcnt1.wrapping_add(d.pmcnt1), last.pmcnt1);
}
#[kani::proof]
#[kani::unwind(5)]
fn busiest() {
    let inputs: [u32; 3] = kani::any();
    let out = select(
        [2, 1],
        &inputs.map(|pmcnt1| Counts {
            pmcnt1,
            ..Counts::default()
        }),
    )
    .unwrap();
    assert_eq!(out[0].index, usize::from(inputs[1] >= inputs[0]));
    assert_eq!(out[0].count.pmcnt1, inputs[0].max(inputs[1]));
    assert_eq!(out[1].index, 2);
    assert_eq!(out[1].count.pmcnt1, inputs[2]);
}
#[kani::proof]
#[kani::unwind(4)]
fn coverage() {
    let [a, b] = kani::any::<[usize; 2]>();
    let n: usize = kani::any();
    let ok = covers(&[a, b], n);
    assert_eq!(ok, a > 0 && b > 0 && (a as u128 + b as u128) == n as u128);
}
#[kani::proof]
fn load_range() {
    let total = u64::from(kani::any::<u8>());
    let busy = u64::from(kani::any::<u8>());
    kani::assume(busy <= total);
    if let Some(value) = load(busy, total) {
        assert!(value <= 1000);
        assert_eq!(value == 1000, busy == total);
    } else {
        assert_eq!(total, 0);
    }
}
#[kani::proof]
fn rates() {
    let current: u32 = kani::any();
    let minimum: u32 = kani::any();
    let maximum: u32 = kani::any();
    let rate = bounded(kani::any(), current);
    assert!(rate >= current / 2 && u64::from(rate) <= u64::from(current) * 2);
    let limits = Limits { minimum, maximum };
    let result = limits.clamp(rate);
    assert!(result <= maximum);
    assert!(result >= minimum.min(maximum));
    let ms: u32 = kani::any();
    let t = Delay { khz: rate, ms }.duration_ms();
    assert!(t >= u64::from(ms) && t - u64::from(ms) < 10);
}
