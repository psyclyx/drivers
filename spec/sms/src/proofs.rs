//! Bounds of what a stranger can send.
use crate::{
    Stamp, Text,
    text::{Alphabet, coding, escaped},
};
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
/// Six bytes of letters of seven bits, of up to seven units. The next proofs
/// have the other alphabets, so the three together have whatever a coding
/// byte can say, with any class.
#[kani::proof]
#[kani::unwind(9)]
#[kani::stub(crate::text::coding, seven)]
#[kani::stub(crate::text::escaped, any_letter)]
fn short_texts_never_panic() {
    short_text();
}
#[kani::proof]
#[kani::unwind(5)]
#[kani::stub(crate::text::coding, wide)]
fn short_wide_texts_never_panic() {
    short_text();
}
#[kani::proof]
#[kani::unwind(4)]
#[kani::stub(crate::text::coding, other)]
fn short_other_texts_never_panic() {
    short_text();
}
/// And no coding byte or letter after an escape panics.
#[kani::proof]
#[kani::unwind(11)]
fn codings_never_panic() {
    let _ = escaped(kani::any());
    let (_, class) = coding(kani::any());
    assert!(class.is_none_or(|c| c < 4));
}
fn any_letter(_: u8) -> Option<char> {
    kani::any()
}
fn seven(_: u8) -> (Alphabet, Option<u8>) {
    (Alphabet::Seven, kani::any())
}
fn wide(_: u8) -> (Alphabet, Option<u8>) {
    (Alphabet::Wide, kani::any())
}
fn other(_: u8) -> (Alphabet, Option<u8>) {
    (Alphabet::Other, kani::any())
}
fn short_text() {
    let bytes: [u8; 6] = kani::any();
    let units: u8 = kani::any();
    kani::assume(units <= 7);
    if let Ok(text) = Text::new(kani::any(), kani::any(), units, &bytes) {
        assert!(text.letters().count() <= 7);
        assert!(text.bytes().len() <= 6);
    }
}
