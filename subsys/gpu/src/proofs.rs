//! Kani harnesses.
use crate::{Counter, Observed, Point, Timeline};

/// A timeline in any reachable state: `issue` keeps the distance within the
/// window, `observe` keeps `done` between its old value and `issued`.
fn any_timeline<W: Counter>() -> Timeline<W> {
    let start: u64 = kani::any();
    let out: u64 = kani::any();
    kani::assume(out <= W::WINDOW && start <= u64::MAX - out);
    Timeline::at(start, start + out)
}

/// Whatever the memory holds, completion never goes back and never passes
/// what was issued, and the true value is recognised exactly.
fn observe<W: Counter + kani::Arbitrary>() {
    let mut t = any_timeline::<W>();
    let (before, issued) = (t.done(), t.issued());
    let seen = t.observe(kani::any());
    assert!(t.done() >= before && t.done() <= issued && t.issued() == issued);
    assert_eq!(matches!(seen, Observed::Advanced(_)), t.done() > before);

    let mut t = any_timeline::<W>();
    let truth: u64 = kani::any();
    kani::assume(truth >= t.done() && truth <= t.issued());
    let _ = t.observe(W::truncate(truth));
    assert_eq!(t.done(), truth);
}

#[kani::proof]
fn observe_is_monotonic_and_exact_u32() {
    observe::<u32>();
}

#[kani::proof]
fn observe_is_monotonic_and_exact_u64() {
    observe::<u64>();
}

/// A value from the past is never mistaken for progress.
#[kani::proof]
fn stale_values_are_implausible() {
    let mut t = any_timeline::<u32>();
    let back: u64 = kani::any();
    kani::assume(back > 0 && back < 1 << 31 && back <= t.done());
    let done = t.done();
    assert_eq!(t.observe(u32::truncate(done - back)), Observed::Implausible);
    assert_eq!(t.done(), done);
}

/// Issued points are pending until reached, and done from then on.
#[kani::proof]
fn points_follow_the_count() {
    let mut t = any_timeline::<u32>();
    if let Some(p) = t.issue() {
        assert_eq!(t.is_done(p), Some(false));
        assert!(t.issued() - t.done() <= u32::WINDOW);
        let foreign = Point {
            timeline: t.id().wrapping_add(1),
            ..p
        };
        assert_eq!(t.is_done(foreign), None);
        t.abandon();
        assert_eq!(t.is_done(p), Some(true));
    }
}
