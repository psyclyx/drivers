//! Frames, numbers and the image choice.
use crate::{Buffer, Image, wire};
/// A frame is refused exactly if the address does not fit into its content,
/// for any length and any offset. What is in the frames that are not refused
/// is proved below.
#[kani::proof]
#[kani::unwind(2)]
fn addresses_stay_inside() {
    let body = [0u8; LONGEST];
    let len: usize = kani::any();
    kani::assume(len <= body.len());
    let b = Buffer {
        offset: kani::any(),
        address: kani::any(),
    };
    let mut dst = [0; wire::TX];
    let r = wire::frame(&mut dst, kani::any(), &body[..len], &[b]);
    assert_eq!(r.is_ok(), len >= 8 && b.offset <= len - 8);
}
// The other half: with any length that lets an address fit at `offset`, it is
// there and all other content stays as it was. One proof for a few offsets
// each, up to the last one that the proof above lets through. An offset that
// is known is much easier than any offset.
#[kani::proof]
#[kani::unwind(5)]
fn addresses_at_0_to_3() {
    (0..=3).for_each(address_goes_to);
}
#[kani::proof]
#[kani::unwind(5)]
fn addresses_at_4_to_7() {
    (4..=7).for_each(address_goes_to);
}
#[kani::proof]
#[kani::unwind(5)]
fn addresses_at_8_to_11() {
    (8..=11).for_each(address_goes_to);
}
#[kani::proof]
#[kani::unwind(6)]
fn addresses_at_12_to_16() {
    (12..=LONGEST - 8).for_each(address_goes_to);
}
const LONGEST: usize = 24;
fn address_goes_to(offset: usize) {
    let body = [0u8; LONGEST];
    let len: usize = kani::any();
    kani::assume(len >= offset + 8 && len <= body.len());
    let address: u64 = kani::any();
    let number: u32 = kani::any();
    let mut dst = [0; wire::TX];
    let b = Buffer { offset, address };
    let n = wire::frame(&mut dst, number, &body[..len], &[b]).unwrap();
    assert_eq!(n, len + wire::HEADER);
    let (got, content) = wire::parse(&dst[..n]).unwrap();
    assert!(got == number && content.len() == len);
    let i: usize = kani::any();
    kani::assume(i < len);
    let want = match i.checked_sub(offset) {
        Some(i) if i < 8 => address.to_le_bytes()[i],
        _ => 0,
    };
    assert_eq!(content[i], want);
}
#[kani::proof]
fn any_frame_parses_or_not() {
    let raw: [u8; 12] = kani::any();
    let n: usize = kani::any();
    kani::assume(n <= raw.len());
    assert_eq!(wire::parse(&raw[..n]).is_some(), n > wire::HEADER);
}
#[kani::proof]
fn image() {
    let fuses: [bool; 2] = kani::any();
    let emulation: u32 = kani::any();
    let i = Image::choose(fuses, emulation);
    if emulation & 3 == 0 {
        assert_eq!(i == Image::Production, fuses[0] == fuses[1]);
    } else {
        assert_eq!(i == Image::None, emulation & 1 == 0);
    }
}
