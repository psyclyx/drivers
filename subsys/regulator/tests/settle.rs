//! Lost replies, overlapping rail changes and repeated cancellation.
use hw::time::us;
use proptest::prelude::*;
use regulator::Settle;
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn a_lost_reply_starts_the_full_wait_after_bus_recovery() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut s = Settle::new();
    s.arm(us(30));
    h.advance(us(500));
    assert!(s.pending());
    let start = h.now();
    h.run(s.finish(&h));
    assert_eq!(h.now().since(start), us(30));
    assert!(!s.pending());
    h.run(s.finish(&h));
    assert_eq!(h.now().since(start), us(30));
}

#[test]
fn repeated_cancellation_honors_the_first_deadline() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut s = Settle::default();
    let start = h.now();
    s.arm(us(8));
    for _ in 0..7 {
        assert_eq!(h.run_within(us(1), s.finish(&h)), None);
        assert!(s.pending());
    }
    h.run(s.finish(&h));
    assert!(!s.pending());
    assert_eq!(h.now().since(start), us(8));
}

proptest! {
    #[test]
    fn independent_changes_keep_the_latest_deadline(a in 2..5000u64, b in 0..5000u64, c in 0..5000u64) {
        let h=Sim::new(FlatRegs::new(0),DMA_BASE);
        let mut s=Settle::new();
        let start=h.now();
        s.arm(us(a));
        prop_assert!(h.run_within(us(1),s.finish(&h)).is_none());
        s.arm(us(b));
        s.arm(us(c));
        h.run(s.finish(&h));
        prop_assert!(!s.pending());
        prop_assert_eq!(h.now().since(start),us(a.max(1+b.max(c))));
    }
}
