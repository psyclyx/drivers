use crate::wire;
#[kani::proof]
fn fields() {
    let (old, bit, v): (u32, u8, u8) = kani::any();
    let result = wire::nibble(old, bit, v);
    let shift = 4 * (bit % 8);
    assert_eq!(result >> shift & 15, u32::from(v % 16));
    assert_eq!((old ^ result) & !(15 << shift), 0);
}
#[kani::proof]
fn service() {
    let v: u32 = kani::any();
    if let Some((b, p)) = wire::service(v) {
        assert!(b < 31 && p < 8);
        assert_eq!(u32::from((b + 1) * 8 + p), v & 255);
    } else {
        assert_eq!(v & 248, 0);
    }
}

#[kani::proof]
fn filters() {
    let lanes: u8 = kani::any();
    kani::assume((1..=4).contains(&lanes));
    let i: u8 = kani::any();
    kani::assume(i < 4);
    let mask = crate::suspend::lane_mask(lanes);
    assert_eq!((mask >> (8 * i)) as u8, if i < lanes { 255 } else { 0 });
}

#[kani::proof]
#[kani::unwind(9)]
fn wake_bits() {
    let (first, width, bit, bits): (u8, u8, u8, u32) = kani::any();
    kani::assume(first < 96 && (1..=8).contains(&width) && bit < 96);
    let mut wake = [0; 3];
    crate::suspend::merge(&mut wake, first, width, bits);
    let selected = wake[usize::from(bit / 32)] >> (bit % 32) & 1 != 0;
    let expected = bit >= first && bit - first < width && bits >> (bit - first) & 1 != 0;
    assert_eq!(selected, expected);
}

#[kani::proof]
fn bank_masks() {
    let (width, bit): (u8, u8) = kani::any();
    kani::assume((1..=8).contains(&width) && bit < 8);
    let (pins, sleep, pads) = crate::suspend::bank_masks(width);
    let present = bit < width;
    assert_eq!((pins >> bit) & 1, u32::from(present));
    assert_eq!((sleep >> (bit * 2)) & 3, if present { 3 } else { 0 });
    assert_eq!((pads >> (bit * 4)) & 15, if present { 15 } else { 0 });
}
