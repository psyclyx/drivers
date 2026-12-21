//! Scalar and group invariants.
use super::{Limits, Timing, Tracker, Vote, bit, mask};
use hw::Instant;
#[kani::proof]
fn masks() {
    let count: usize = kani::any();
    let v = mask(count);
    assert_eq!(v.is_some(), count <= 64);
    if let Some(v) = v {
        assert_eq!(v.count_ones() as usize, count);
        assert_eq!(v & v.wrapping_add(1), 0);
    }
    let f = bit(count);
    assert_eq!(f.is_some(), count < 64);
    if let Some(f) = f {
        assert_eq!(f.trailing_zeros() as usize, count);
        assert!(f.is_power_of_two());
    }
}
fn limits() -> Limits {
    Limits {
        wake: if kani::any() {
            Some(Instant::from_nanos(kani::any()))
        } else {
            None
        },
        latency_us: kani::any(),
    }
}
#[kani::proof]
fn composition() {
    let a = limits();
    let b = limits();
    let now = Instant::from_nanos(kani::any());
    let c = a.combine(b);
    assert_eq!(
        c.remaining_ns(now),
        a.remaining_ns(now).min(b.remaining_ns(now))
    );
    let t = Timing {
        entry_us: kani::any(),
        exit_us: kani::any(),
        minimum_us: kani::any(),
    };
    assert_eq!(t.fits(now, c), t.fits(now, a) && t.fits(now, b));
}
#[kani::proof]
#[kani::unwind(4)]
fn votes() {
    let online: u64 = kani::any();
    kani::assume(online < 8);
    let mut tracker = Tracker::<3>::new(online).unwrap();
    let i: usize = kani::any();
    let vote = Vote {
        level: kani::any(),
        limits: limits(),
    };
    let accepted = tracker.enter(i, vote);
    assert_eq!(accepted, i < 3 && online & (1 << i) != 0);
    assert_eq!(tracker.idle() & !online, 0);
    assert!(!tracker.enter(i, vote));
    if accepted {
        assert_eq!(tracker.group(1 << i), Some(vote));
        assert!(!tracker.set_online(0));
        assert_eq!(tracker.exit(i), Some(vote));
    }
    assert_eq!(tracker.idle(), 0);
    assert!(tracker.group(online).is_none());
}
#[kani::proof]
#[kani::unwind(4)]
fn aggregate() {
    let mut t = Tracker::<3>::new(7).unwrap();
    let a: u8 = kani::any();
    let b: u8 = kani::any();
    assert!(t.enter(
        0,
        Vote {
            level: a,
            limits: Limits::ANY
        }
    ));
    assert!(t.enter(
        1,
        Vote {
            level: b,
            limits: Limits::ANY
        }
    ));
    assert_eq!(t.group(3).unwrap().level, a.min(b));
    assert_eq!(t.group(7), None);
    assert!(t.set_online(3));
    assert_eq!(t.group(7), t.group(3));
}

#[kani::proof]
fn counter_wrap() {
    use crate::exynos::Counters;
    let a = Counters {
        ap_down: kani::any(),
        mif_down: kani::any(),
        early: kani::any(),
        mif_request: kani::any(),
    };
    let b = Counters {
        ap_down: kani::any(),
        mif_down: kani::any(),
        early: kani::any(),
        mif_request: kani::any(),
    };
    let d = b.since(a);
    assert_eq!(d.ap_down == 0, a.ap_down == b.ap_down);
    assert_eq!(d.mif_down.wrapping_add(a.mif_down), b.mif_down);
    assert_eq!(d.early.wrapping_add(a.early), b.early);
    assert_eq!(d.mif_request, a.mif_request);
}
