//! Differences of readings.
use crate::Sample;
use hw::Instant;
/// A difference leads back to the later reading, and only a counter that
/// fell has none.
#[kani::proof]
fn differences() {
    let at = Instant::from_nanos(0);
    let sample = |cycles| Sample { cycles, at };
    let (old, new) = (sample(kani::any()), sample(kani::any()));
    match new.cycles_since(&old) {
        Some(d) => assert!(old.cycles + d == new.cycles),
        None => assert!(new.cycles < old.cycles),
    }
}
