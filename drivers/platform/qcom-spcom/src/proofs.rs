//! Frames, numbers and the image choice.
use crate::{Buffer, Image, wire};
#[kani::proof]
#[kani::unwind(6)]
fn addresses_stay_inside() {
    let body = [0u8; 24];
    let len: usize = kani::any();
    kani::assume(len <= body.len());
    let b = Buffer {
        offset: kani::any(),
        address: kani::any(),
    };
    let mut dst = [0; wire::TX];
    let number: u32 = kani::any();
    let r = wire::frame(&mut dst, number, &body[..len], &[b]);
    let fits = len >= 8 && b.offset <= len - 8;
    assert_eq!(r.is_ok(), fits);
    if let Ok(n) = r {
        assert_eq!(n, len + wire::HEADER);
        let (got, content) = wire::parse(&dst[..n]).unwrap();
        assert!(got == number && content.len() == len);
        let i: usize = kani::any();
        kani::assume(i < 8);
        assert_eq!(content[b.offset + i], b.address.to_le_bytes()[i]);
    }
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
