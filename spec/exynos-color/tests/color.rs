//! Numerical and boundary regressions.
use exynos_color::{Curve, HORIZONTAL, Precision, VERTICAL, pairs, tap};
use proptest::prelude::*;

fn check<const T: usize>(sets: &[[[i16; 9]; T]; 7], hash: u32) {
    let mut digest = 2_166_136_261u32;
    for bank in sets {
        for h in bank.iter().flatten().copied() {
            assert!((-1024..=1023).contains(&h));
            digest = (digest ^ u32::from(h.cast_unsigned())).wrapping_mul(16_777_619);
        }
        for phase in 0..9 {
            assert_eq!(bank.iter().map(|row| row[phase]).sum::<i16>(), 512);
        }
    }
    assert_eq!(digest, hash);
}
#[test]
fn taps_are_exact_and_preserve_constant_color() {
    check(&HORIZONTAL, 0x520d_09fd);
    check(&VERTICAL, 0x1185_17fd);
}

#[test]
fn thresholds_and_their_neighbors() {
    for p in [Precision::Display, Precision::Compositor] {
        for i in 0..6 {
            let step = p.one() * 8 / (8 - i);
            assert_eq!(p.filter(step - 1), i as usize);
            assert_eq!(p.filter(step), i as usize);
            assert_eq!(p.filter(step + 1), i as usize + 1);
        }
        assert_eq!(p.filter(u32::MAX), 6);
    }
}

#[test]
fn even_odd_and_empty() {
    assert_eq!(pairs(&[]).next(), None);
    assert_eq!(pairs(&[1, 2, 3]).collect::<Vec<_>>(), [0x2_0001, 3]);
}

#[test]
fn curve_checks_the_last_coordinate() {
    let mut curve = Curve {
        x: [1023; 40],
        y: [65535; 40],
    };
    assert!(curve.fits(1023, 65535));
    curve.x[39] = 1024;
    assert!(!curve.fits(1023, 65535));
    assert!(!curve.fits(1024, 65534));
}

proptest! {
    #[test]
    fn arithmetic_filter_bound(s in any::<u32>(),display in any::<bool>()){
        let p=if display{Precision::Display}else{Precision::Compositor};
        let expected=(3..=8u64).filter(|i| u64::from(s)*i>8*u64::from(p.one())).count();
        prop_assert_eq!(p.filter(s),expected);
    }

    #[test]
    fn signed_reconstruction(v in -1024i16..=1023){
        prop_assert_eq!((tap(v)<<21).cast_signed()>>21,i32::from(v));
    }
    #[test]
    fn unpack_matches(values in prop::collection::vec(any::<u16>(),0..100)){
        let packed=pairs(&values);
        prop_assert_eq!(packed.len(),values.len().div_ceil(2));
        let actual=packed.flat_map(|v|[v as u16,(v>>16) as u16]).take(values.len()).collect::<Vec<_>>();
        prop_assert_eq!(actual,values);
    }
}
