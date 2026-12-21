use super::Binary64;
#[kani::proof]
fn classify() {
    let bits = kani::any::<u64>();
    let v = Binary64::from_bits(bits);
    let mag = bits & 0x7fff_ffff_ffff_ffff;
    assert_eq!(v.to_bits(), bits);
    assert_eq!(v.is_zero(), mag == 0);
    assert_eq!(v.is_finite(), mag < 0x7ff0_0000_0000_0000);
    assert_eq!(v.is_nan(), mag > 0x7ff0_0000_0000_0000);
    assert_eq!(v.sign_bit(), bits >> 63 != 0);
}
#[kani::proof]
fn tiny() {
    let b = kani::any::<u64>();
    let d = kani::any::<u32>();
    kani::assume(b & 0x7fff_ffff_ffff_ffff < 990 << 52);
    kani::assume(d != 0);
    assert_eq!(Binary64::from_bits(b).scaled(d), Some(0));
}
#[kani::proof]
fn too_large() {
    let b = kani::any::<u64>();
    kani::assume(b & 0x7fff_ffff_ffff_ffff > 1086 << 52);
    assert_eq!(Binary64::from_bits(b).scaled(1), None);
}
#[kani::proof]
fn exact() {
    let n = i64::from(kani::any::<i16>());
    let v = Binary64::from_scaled(n, 1).unwrap();
    assert!(v.is_finite());
    assert_eq!(v.scaled(1), Some(n));
}
#[kani::proof]
fn halfway() {
    let n = i64::from(kani::any::<u8>());
    let v = Binary64::from_scaled(n, 2).unwrap();
    assert_eq!(v.scaled(1), Some(n / 2 + i64::from(n % 4 == 3)));
}
