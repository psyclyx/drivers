//! Conversion boundaries and exact-rational properties.
use binary32::Binary32;
use proptest::prelude::*;

#[test]
fn identity() {
    for bits in [
        0,
        0x8000_0000,
        1,
        0x807f_ffff,
        0x0080_0000,
        0x7f7f_ffff,
        0xff80_0000,
        0x7fc0_0123,
        0xff80_0001,
    ] {
        let n = Binary32::from_bits(bits);
        let host = f32::from_bits(bits);
        assert_eq!(n.to_bits(), bits);
        assert_eq!(n.is_nan(), host.is_nan());
        assert_eq!(n.is_finite(), host.is_finite());
        assert_eq!(n.sign_bit(), host.is_sign_negative());
        assert_eq!(n.is_zero(), host == 0.0);
        assert_eq!(n.scaled(0), None);
        if !n.is_finite() {
            assert_eq!(n.scaled(1), None);
        }
    }
    assert_ne!(Binary32::from_bits(0), Binary32::from_bits(0x8000_0000));
    assert_eq!(Binary32::from_scaled(1, 0), None);
}

#[test]
fn halves_round_to_even() {
    for (n, expected) in [(1, 0), (3, 2), (5, 2), (7, 4)] {
        for sign in [-1, 1] {
            let value = Binary32::from_scaled(sign * n, 2).unwrap();
            assert_eq!(value.scaled(1), Some(sign * expected));
        }
    }
    for (n, expected) in [
        (16_777_217, 16_777_216),
        (16_777_219, 16_777_220),
        (33_554_431, 33_554_432),
    ] {
        assert_eq!(
            Binary32::from_scaled(n, 1).unwrap().scaled(1),
            Some(expected)
        );
    }
}

#[test]
fn signed_extremes() {
    assert_eq!(
        Binary32::from_scaled(i64::MIN, 1).unwrap().scaled(1),
        Some(i64::MIN)
    );
    assert_eq!(Binary32::from_scaled(i64::MAX, 1).unwrap().scaled(1), None);
    assert_eq!(Binary32::from_scaled(i64::MIN, 1).unwrap().scaled(2), None);
    assert_eq!(
        Binary32::from_bits(0x5eff_ffff).scaled(1),
        Some(i64::MAX - ((1 << 39) - 1))
    );
    assert_eq!(
        Binary32::from_scaled(1, u32::MAX).unwrap().scaled(u32::MAX),
        Some(1)
    );
    assert_eq!(Binary32::from_bits(0x007f_ffff).scaled(u32::MAX), Some(0));
    assert_eq!(Binary32::from_bits(0x2f00_0000).scaled(u32::MAX), Some(0));
    assert_eq!(Binary32::from_bits(0x2f00_0001).scaled(u32::MAX), Some(1));
}

proptest! {
 #[test]
 fn compare_host_encoding(n in any::<i32>(), units in 1u16..) {
  // Double has enough guard bits for these bounded fractions.
  let expected=(f64::from(n)/f64::from(units)) as f32;
  prop_assert_eq!(Binary32::from_scaled(n.into(),units.into()).unwrap().to_bits(), expected.to_bits());
 }
 #[test]
 fn compare_host_decoding(bits in any::<u32>(),units in 1u32..1<<28) {
  let x=(f64::from(f32::from_bits(bits))*f64::from(units)).round_ties_even();
  let range=-9_223_372_036_854_775_808.0..9_223_372_036_854_775_808.0;
  prop_assert_eq!(Binary32::from_bits(bits).scaled(units),range.contains(&x).then_some(x as i64));
 }
 #[test]
 fn exact_error_bound(value in any::<i64>(),units in 1u32..){
   let encoded=Binary32::from_scaled(value,units).unwrap();
   prop_assert!(encoded.is_finite());
   prop_assert_eq!(encoded.sign_bit(),value<0);
   if value==0{prop_assert!(encoded.is_zero());return Ok(());}
   let bits=encoded.to_bits();
   let m=u128::from((bits&0x007f_ffff)|0x0080_0000);
   let e=(bits>>23)&255;
   let n=u128::from(value.unsigned_abs())<<150u32.saturating_sub(e);
   let unit=u128::from(units)<<e.saturating_sub(150);
   let encoded_mag=m*unit;
   // Immediately below a power of two the spacing is one half.
   let nearest=n.abs_diff(encoded_mag)*if n<encoded_mag && m==1<<23 {4}else{2};
   prop_assert!(nearest<unit||(nearest==unit&&m%2==0));
 }
}
