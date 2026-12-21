//! Exact-rational boundaries for wire conversion.
use binary64::Binary64;
use proptest::prelude::*;

#[test]
fn special_values() {
    for b in [
        0,
        1,
        1 << 63,
        (1 << 52) - 1,
        1 << 52,
        0x7fef_ffff_ffff_ffff,
        0x7ff0_0000_0000_0000,
        0x7ff0_0000_0000_0001,
        0xfff8_0000_0000_0123,
    ] {
        let v = Binary64::from_bits(b);
        let host = f64::from_bits(b);
        assert_eq!(v.to_bits(), b);
        assert_eq!(v.sign_bit(), host.is_sign_negative());
        assert_eq!(v.is_finite(), host.is_finite());
        assert_eq!(v.is_nan(), host.is_nan());
        assert_eq!(v.is_zero(), host == 0.0);
        assert_eq!(v.scaled(0), None);
        if !v.is_finite() {
            assert_eq!(v.scaled(1), None);
        }
    }
    assert_eq!(Binary64::from_scaled(-1, 0), None);
    assert_ne!(Binary64::from_bits(0), Binary64::from_bits(1 << 63));
}

#[test]
fn boundaries_and_ties() {
    for sign in [-1, 1] {
        for (n, rounded) in [(1, 0), (3, 2), (5, 2), (7, 4)] {
            assert_eq!(
                Binary64::from_scaled(n * sign, 2).unwrap().scaled(1),
                Some(rounded * sign)
            );
        }
        for (n, rounded) in [(1, 0), (3, 4), (5, 4), (7, 8)] {
            let v = (1 << 53) + n;
            assert_eq!(
                Binary64::from_scaled(v * sign, 1).unwrap().scaled(1),
                Some(((1 << 53) + rounded) * sign)
            );
        }
    }
    assert_eq!(
        Binary64::from_scaled(i64::MIN, 1).unwrap().scaled(1),
        Some(i64::MIN)
    );
    assert_eq!(Binary64::from_scaled(i64::MAX, 1).unwrap().scaled(1), None);
    assert_eq!(
        Binary64::from_bits((1086 << 52) - 1).scaled(1),
        Some(i64::MAX - 1023)
    );
    assert_eq!(Binary64::from_bits(990 << 52).scaled(u32::MAX), Some(0));
    assert_eq!(
        Binary64::from_bits((990 << 52) + (1 << 21)).scaled(u32::MAX),
        Some(1)
    );
    assert_eq!(
        Binary64::from_scaled(1, u32::MAX).unwrap().scaled(u32::MAX),
        Some(1)
    );
}

proptest! {
#[test] fn coordinates(nd in -180_000_000_000i64..=180_000_000_000){
 let v=Binary64::from_scaled(nd,1_000_000_000).unwrap();
 prop_assert_eq!(v.scaled(1_000_000_000),Some(nd));
}
#[test] fn encode(n in any::<i32>(),units in 1u32..){
 let expected=(f64::from(n)/f64::from(units)).to_bits();
 prop_assert_eq!(Binary64::from_scaled(i64::from(n),units).unwrap().to_bits(),expected);
}
#[test] fn decode(bits in any::<u64>(),shift in 0u32..32){
 // Scaling by an exact power of two cannot lose low bits.
 let units=1u32<<shift;
 let x=(f64::from_bits(bits)*f64::from(units)).round_ties_even();
 let range=-9_223_372_036_854_775_808.0..9_223_372_036_854_775_808.0;
 prop_assert_eq!(Binary64::from_bits(bits).scaled(units),range.contains(&x).then_some(x as i64));
}
#[test] fn exact_rational(value in any::<i64>(),units in 1u32..){
 let v=Binary64::from_scaled(value,units).unwrap();
 prop_assert!(v.is_finite());
 prop_assert_eq!(v.sign_bit(),value<0);
 if value==0 {prop_assert!(v.is_zero());return Ok(());}
 let bits=v.to_bits();
 let m=u128::from((bits&((1<<52)-1))|(1<<52));
 let e=((bits>>52)&2047) as u32;
 let n=u128::from(value.unsigned_abs())<<1075u32.saturating_sub(e);
 let unit=u128::from(units)<<e.saturating_sub(1075);
 let approx=m*unit;
 // Spacing halves immediately below a power of two.
 let error=n.abs_diff(approx)*if n<approx && m==1<<52{4}else{2};
 prop_assert!(error<unit||(error==unit && m%2==0));
}
}
