//! Bounds of what a stranger can send.
use crate::{Stamp, Text};
#[kani::proof]
fn times_stay_in_range() {
    let stamp = Stamp(kani::any());
    if let Some([year, month, day, hour, minute, second]) = stamp.parts() {
        assert!(year < 100 && (1..=12).contains(&month) && (1..=31).contains(&day));
        assert!(hour < 24 && minute < 60 && second < 60);
    }
    if let Some(zone) = stamp.zone() {
        assert!((-79..=79).contains(&zone));
    }
}
#[kani::proof]
#[kani::unwind(12)]
fn short_texts_never_panic() {
    let bytes: [u8; 6] = kani::any();
    let units: u8 = kani::any();
    kani::assume(units <= 7);
    if let Ok(text) = Text::new(kani::any(), kani::any(), units, &bytes) {
        assert!(text.letters().count() <= 7);
        assert!(text.bytes().len() <= 6);
    }
}
