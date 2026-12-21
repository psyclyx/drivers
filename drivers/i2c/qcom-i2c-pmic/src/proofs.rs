use crate::wire;
#[kani::proof]
fn line_and_summary() {
    let x: u8 = kani::any();
    let (reg, mask) = wire::summary(x);
    assert_eq!(reg, 0x50 + (x >> 3));
    assert_eq!(mask.count_ones(), 1);
    assert_eq!((reg - 0x50) * 8 + mask.trailing_zeros() as u8, x);
    assert_eq!(wire::mask(x).is_some(), x < 8);
    if x < 8 {
        assert_eq!(wire::mask(x), Some(mask));
    }
}
#[kani::proof]
#[kani::unwind(12)]
fn write_span() {
    let r: u16 = kani::any();
    let data: [u8; 9] = kani::any();
    let len: usize = kani::any();
    kani::assume(len <= 9);
    let mut temp = [0; 10];
    if let Some(encoded) = wire::write_frame(&mut temp, r, &data[..len]) {
        assert_eq!(u16::from_be_bytes([encoded[0], encoded[1]]), r);
        assert_eq!(encoded.len(), 2 + len);
        assert!(len > 0 && len <= 8);
        let i: usize = kani::any();
        kani::assume(i < len);
        assert_eq!(encoded[2 + i], data[i]);
    } else {
        assert!(len == 0 || len > 8 || usize::from(r as u8) + len > 256);
    }
}
