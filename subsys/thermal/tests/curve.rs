//! Round trips across the full signed temperature interval.
use proptest::prelude::*;
use thermal::{Curve, Error, Rounding::Hotter};
#[test]
fn bad_points_and_out_of_range_trips() {
    for points in [&[][..], &[(0, 0)], &[(1, 1), (2, 2)], &[(1, 2), (0, 2)]] {
        assert_eq!(Curve::new(points).unwrap_err(), Error::Order);
    }
    let c = Curve::new(&[(250, -33000), (110, 20000), (50, 70000)]).unwrap();
    assert_eq!(c.temperature(1000), -33000);
    assert_eq!(c.temperature(0), 70000);
    assert_eq!(c.temperature(110), 20000);
    assert_eq!(c.threshold(20000), Ok(110));
    assert_eq!(c.threshold(-33001), Err(Error::Range));
    assert_eq!(c.threshold(70001), Err(Error::Range));
}
#[test]
fn opposite_directions_at_a_negative_temperature() {
    let c = Curve::new(&[(17, -5), (14, -1), (13, 4)]).unwrap();
    assert_eq!(c.temperature(16), -4);
    assert_eq!(c.temperature_rounded(16, Hotter), -3);
    assert_eq!(c.threshold(-3), Ok(16));
    assert_eq!(c.threshold_rounded(-3, Hotter), Ok(15));
    assert_eq!(c.threshold_rounded(-6, Hotter), Err(Error::Range));
    assert_eq!(c.threshold_rounded(5, Hotter), Err(Error::Range));
    assert_eq!(c.temperature_rounded(0, Hotter), 4);
    assert_eq!(c.temperature_rounded(18, Hotter), -5);
}
proptest! {
    #[test]
    fn both_directions_match_exact_fractions(top in 1u32..=u32::MAX, code:u32, temp:i32) {
        let table=[(top,i32::MIN),(0,i32::MAX)];
        let c=Curve::new(&table).unwrap();
        let span=u64::from(u32::MAX);
        let width=u64::from(top);
        let distance=u64::from(top.saturating_sub(code));
        let value=u64::from(i32::MAX.abs_diff(temp));
        prop_assert_eq!(u64::from(c.temperature(code).abs_diff(i32::MIN)),distance*span/width);
        prop_assert_eq!(u64::from(c.temperature_rounded(code,Hotter).abs_diff(i32::MIN)),(distance*span).div_ceil(width));
        prop_assert_eq!(c.threshold(temp),Ok((value*width).div_ceil(span) as u32));
        prop_assert_eq!(c.threshold_rounded(temp,Hotter),Ok((value*width/span) as u32));
    }
    #[test]
    fn endpoints_may_span_all_32_bits(code:u32){
        let c=Curve::new(&[(u32::MAX,i32::MIN),(0,i32::MAX)]).unwrap();
        prop_assert_eq!(c.threshold(c.temperature(code)),Ok(code));
    }
    #[test]
    fn resolution_is_monotonic(a:u32,b:u32){
        let c=Curve::new(&[(u32::MAX,i32::MIN),(950_000,5000),(0,i32::MAX)]).unwrap();
        prop_assert!(c.temperature(a.min(b))>=c.temperature(a.max(b)));
    }
}
