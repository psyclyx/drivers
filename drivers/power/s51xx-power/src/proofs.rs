//! Sideband and policy invariants.
use crate::{Policy, Speed, memory::Region};
#[kani::proof]
fn policy() {
    let p = Policy {
        threshold: kani::any(),
        hysteresis: kani::any(),
    };
    let v: u64 = kani::any();
    let low = u64::from(p.threshold);
    let high = low + u64::from(p.hysteresis);
    match p.target(v) {
        Some(Speed::Minimum) => assert!(v <= low),
        Some(Speed::Maximum) => assert!(v > high),
        None => assert!(low < v && v <= high),
    }
}
#[kani::proof]
fn region() {
    let r = Region::identity(kani::any(), kani::any());
    let bits: u8 = kani::any();
    if r.valid(4096, bits) {
        assert_eq!(r.bytes % 4096, 0);
        assert_eq!(r.physical % 4096, 0);
        assert!(r.bytes > 0);
        let last = r.iova + r.bytes - 1;
        assert!(bits == 64 || last >> bits == 0);
    }
}
#[kani::proof]
fn next_level() {
    let level: bool = kani::any();
    let low: bool = kani::any();
    let line = gpio::Line {
        pin: (),
        active_low: low,
    };
    let trigger = crate::irq::trigger(line, level);
    let physical = level ^ low;
    assert!(trigger.asserted(physical, !physical));
    assert!(!trigger.asserted(!physical, physical));
}

#[kani::proof]
#[kani::unwind(5)]
fn queue_thresholds() {
    use crate::traffic::{Measure, Meter, Protocol, Queues, Rule, Step, Timing};
    use hw::Instant;
    let timing = Timing {
        trigger_min_ms: 1,
        trigger_max_ms: 2,
        monitor_ms: 2,
        hold_ms: 1,
        idle_ms: 2,
        stop_mbps: 1,
    };
    let mut meter = Meter::new(Instant::ZERO, timing).unwrap();
    let table = [
        Step {
            raise: 4,
            lower_mbps: 2,
            value: 1,
        },
        Step {
            raise: 10,
            lower_mbps: 5,
            value: 2,
        },
    ];
    let mut rule = Rule::new(0u8, &table, Protocol::All, Measure::Downlink).unwrap();
    let depth: u32 = kani::any();
    let s = meter.sample(
        Instant::ZERO,
        Queues {
            downlink: depth,
            ..Queues::default()
        },
    );
    let change = rule.update(s);
    assert_eq!(change.is_some(), depth >= 4);
    assert_eq!(rule.target(), u8::from(depth >= 4) + u8::from(depth >= 10));
    assert_eq!(rule.update(s), None);
    assert_eq!(rule.reset().is_some(), depth >= 4);
    assert_eq!(rule.level(), 0);
}
