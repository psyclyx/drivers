//! Mapping and epoch boundaries.
use crate::{BYTES, Binding, Change, Observation, Source};
fn binding(offset: usize, len: usize) -> Binding {
    Binding {
        offset,
        len,
        source: Source {
            partition: None,
            item: 0,
        },
    }
}
#[kani::proof]
fn item_fit() {
    let b = binding(kani::any(), kani::any());
    let end: usize = kani::any();
    assert_eq!(
        b.fits(end),
        b.len >= BYTES && b.offset.checked_add(b.len).is_some_and(|v| v <= end)
    );
    if b.fits(end) {
        assert!(b.offset + BYTES <= end);
    }
}
#[kani::proof]
fn disjoint_samples() {
    let a = binding(kani::any(), BYTES);
    let b = binding(kani::any(), BYTES);
    assert_eq!(a.overlaps(b), b.overlaps(a));
    if !a.overlaps(b) && a.offset <= b.offset {
        assert!(a.offset + BYTES <= b.offset);
    }
}
fn observation() -> Observation {
    Observation {
        version: kani::any(),
        count: kani::any(),
        now: kani::any(),
        asleep: kani::any(),
    }
}
#[kani::proof]
fn first_sample() {
    let current = observation();
    assert_eq!(Change::between(None, current), Change::Baseline);
    assert_eq!(Change::between(Some(current), current), Change::Repeated);
}
#[kani::proof]
fn generation_change() {
    let old = observation();
    let current = observation();
    kani::assume(
        current.version != old.version
            || current.count < old.count
            || current.now < old.now
            || current.asleep < old.asleep,
    );
    assert_eq!(Change::between(Some(old), current), Change::Discontinuity);
}
#[kani::proof]
fn measured_interval() {
    let old = observation();
    let current = observation();
    if let Change::Period(i) = Change::between(Some(old), current) {
        assert_eq!(i.elapsed(), current.now - old.now);
        assert!(i.asleep() <= i.elapsed());
        assert_eq!(current.version, old.version);
    }
}
