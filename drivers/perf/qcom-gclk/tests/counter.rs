//! Readings, clocks and a counter that starts again.
use hw::{Instant, testing::assert_send, time::ms};
use probe::{Faulty, Removal, audit};
use proptest::prelude::*;
use qcom_gclk::{CLUSTER, Counter, Error, Sample};
use qcom_gclk_model::Model;
use sim::{DMA_BASE, Sim};

#[test]
fn clocks() {
    let s = Sim::new(Model::new(3_628_800), DMA_BASE);
    let c = Counter::new(s.mmio());
    let start = c.sample(&s).unwrap();
    // No time passed.
    assert_eq!(c.sample(&s).unwrap().khz_since(&start), None);
    s.advance(ms(4));
    let fast = c.sample(&s).unwrap();
    assert_eq!(fast.cycles_since(&start), Some(4 * 3_628_800));
    assert_eq!(fast.khz_since(&start), Some(3_628_800));
    s.with_device(|m, cx| m.clock(cx.now(), 787_200));
    s.advance(ms(4));
    let slow = c.sample(&s).unwrap();
    assert_eq!(slow.khz_since(&fast), Some(787_200));
    // The mean over both.
    assert_eq!(slow.khz_since(&start), Some(2_208_000));
    s.with_device(|m, cx| m.clock(cx.now(), 0));
    s.advance(ms(4));
    let idle = c.sample(&s).unwrap();
    assert_eq!(idle.khz_since(&slow), Some(0));
    // It starts again: no number, and the next interval is good.
    s.with_device(|m, cx| {
        m.restart(cx.now(), 3);
        m.clock(cx.now(), 1000);
    });
    s.advance(ms(1));
    let again = c.sample(&s).unwrap();
    assert_eq!((again.cycles, again.khz_since(&idle)), (1003, None));
    s.advance(ms(1));
    let r = c.sample(&s).unwrap().khz_since(&again);
    assert_eq!(r, Some(1000));
    s.with_device(|m, _| m.vanish());
    assert_eq!(c.cycles(), Err(Error::Gone));
}
#[test]
fn audit_and_removal() {
    let run = |plan: &Removal| {
        let s = Sim::new(Model::new(1_000_000), DMA_BASE);
        let c = Counter::new(Faulty::new(s.mmio(), plan));
        let r = (0..4).try_for_each(|_| c.sample(&s).map(drop));
        (s, r)
    };
    let whole = Removal::after(u64::MAX);
    let (s, r) = run(&whole);
    r.unwrap();
    assert_eq!(audit::sync(&s.records(), CLUSTER).count(), 0);
    assert_eq!(whole.accesses(), 4);
    for k in 0..=4 {
        let cut = Removal::after(k);
        let want = if k == 4 { Ok(()) } else { Err(Error::Gone) };
        assert_eq!(run(&cut).1, want, "k={k}");
    }
}
#[test]
fn send() {
    assert_send(&Counter::new(hw::testing::ZeroMmio));
}
proptest! {
    /// Any pair of readings has the exact quotient or no number.
    #[test]
    fn any_pair(a: u64, b: u64, ns: u64) {
        let at = Instant::from_nanos;
        let (old, new) = (Sample { cycles: a, at: at(0) }, Sample { cycles: b, at: at(ns) });
        let want = (b >= a && ns != 0)
            .then(|| u128::from(b - a) * 1_000_000 / u128::from(ns.max(1)))
            .and_then(|v| u64::try_from(v).ok());
        prop_assert_eq!(new.khz_since(&old), want);
    }
}
