use super::Binary32;

#[kani::proof]
fn identity() {
    let bits = kani::any::<u32>();
    let n = Binary32::from_bits(bits);
    assert_eq!(n.to_bits(), bits);
    assert_eq!(n.sign_bit(), bits >> 31 != 0);
    assert_eq!(n.is_finite(), bits & 0x7fff_ffff < 0x7f80_0000);
    assert_eq!(n.is_nan(), bits & 0x7fff_ffff > 0x7f80_0000);
    assert_eq!(n.is_zero(), bits & 0x7fff_ffff == 0);
}
#[kani::proof]
fn subnormals_and_signed_zero() {
    let bits = kani::any::<u32>();
    kani::assume(bits & 0x7f80_0000 == 0);
    let d: u32 = kani::any();
    kani::assume(d != 0);
    assert_eq!(Binary32::from_bits(bits).scaled(d), Some(0));
}
#[kani::proof]
fn overflow() {
    let bits = kani::any::<u32>();
    kani::assume((bits & 0x7fff_ffff) > 0x5f00_0000);
    assert_eq!(Binary32::from_bits(bits).scaled(1), None);
}
#[kani::proof]
fn integer_identity() {
    let n = i64::from(kani::any::<i16>());
    let value = Binary32::from_scaled(n, 1).unwrap();
    assert!(value.is_finite());
    assert_eq!(value.scaled(1), Some(n));
}
#[kani::proof]
fn halves() {
    let n = i64::from(kani::any::<u8>());
    let value = Binary32::from_scaled(n, 2).unwrap();
    let round = n / 2 + i64::from(n % 4 == 3);
    assert_eq!(value.scaled(1), Some(round));
}
