//! Image, vector and history geometry and tuning constraints.
use exynos_lme::{Error, Invalid, Layout, Metrics, Plane, Tuning, Vector};
use proptest::prelude::*;

#[test]
fn edge_tiles() {
    let l = Layout::new(31, 19).unwrap();
    assert_eq!(
        l.luma,
        Plane {
            pitch: 32,
            rows: 19,
            bytes: 608
        }
    );
    assert_eq!(
        l.vectors,
        Plane {
            pitch: 16,
            rows: 5,
            bytes: 80
        }
    );
    assert_eq!(
        l.sad,
        Plane {
            pitch: 8,
            rows: 5,
            bytes: 48
        }
    );
    assert_eq!(
        l.history,
        Plane {
            pitch: 4,
            rows: 2,
            bytes: 64
        }
    );
    assert_eq!(l.vector_offset(3, 4), Some(76));
    assert_eq!(l.vector_offset(4, 4), None);
    assert_eq!(l.vector_offset(3, 5), None);
    let l = Layout::new(1008, 756).unwrap();
    assert_eq!(l.luma.pitch, 1008);
    assert_eq!(l.vectors.pitch, 504);
    assert_eq!(l.vectors.rows, 189);
    assert_eq!(
        l.history,
        Plane {
            pitch: 126,
            rows: 48,
            bytes: 6144
        }
    );
    let l = Layout::new(2047, 2047).unwrap();
    assert_eq!(l.vectors.bytes, 524_288);
    assert_eq!(l.history.bytes, 32768);
    for n in [0, 1, 15, 2048, 4095, u32::MAX] {
        assert_eq!(Layout::new(n, 16), Err(Error::Invalid(Invalid::Size)));
        assert_eq!(Layout::new(16, n), Err(Error::Invalid(Invalid::Size)));
    }
}

#[test]
fn metrics() {
    for tuning in [
        Tuning::V21,
        Tuning::V220,
        Tuning {
            search: [16, 17],
            weights: [0, 0, 15, 0],
            metrics: Metrics::SAD,
            noise: 127,
            ..Tuning::V21
        },
    ] {
        tuning.validate().unwrap();
    }
    let cfg = Tuning::V21;
    for t in [
        Tuning {
            search: [128, 129],
            ..cfg
        },
        Tuning {
            search: [15, 16],
            ..cfg
        },
        Tuning {
            metrics: Metrics(16),
            ..cfg
        },
        Tuning {
            metrics: Metrics::NONE,
            ..cfg
        },
        Tuning { noise: 128, ..cfg },
        Tuning {
            weights: [1, 1, 16, 1],
            ..cfg
        },
        Tuning {
            weights: [0, 0, 1, 0],
            ..cfg
        },
    ] {
        assert_eq!(t.validate(), Err(Invalid::Search.into()));
    }
}

proptest! {
 #[test]
 fn surface_sizes(width in 16u32..=2047,height in 16u32..=2047) {
 let result=Layout::new(width,height).unwrap();
 let cols=(width+7)>>3;
 let rows=(height+3)>>2;
 prop_assert_eq!(result.vectors.pitch,cols*4);
 prop_assert_eq!(result.sad.pitch,cols*2);
 prop_assert_eq!(result.sad.rows,rows);
 prop_assert_eq!(result.luma.bytes,((width+15)&!15)*height);
 prop_assert_eq!(result.history.pitch,((width+15)>>4)*2);
 prop_assert_eq!(result.history.rows,(height+15)>>4);
 for plane in [result.luma,result.vectors,result.sad,result.history]{
 prop_assert_eq!(plane.bytes%16,0);
 prop_assert!(plane.pitch*plane.rows<=plane.bytes);
 }
 prop_assert_eq!(result.vector_offset(cols-1,rows-1),Some(cols*rows*4-4));
 prop_assert!(result.vector_offset(cols,0).is_none());
 prop_assert!(result.vector_offset(0,rows).is_none());
 }

 #[test]
 fn hostile_metadata(pitch in any::<u32>(),rows in any::<u32>(),bytes in any::<u32>(),column in any::<u32>(),row in any::<u32>()){
 let plane=Plane{pitch,rows,bytes};
 let l=Layout{luma:plane,vectors:plane,sad:plane,history:plane};
 let exact=u128::from(row)*u128::from(pitch)+4*u128::from(column);
 let valid=row<rows&&column<pitch/4&&exact+4<=u128::from(bytes);
 prop_assert_eq!(l.vector_offset(column,row).map(u128::from),valid.then_some(exact));
 }

 #[test]
 fn lane_codec(x in any::<i16>(),y in any::<i16>()){
 let word=u32::from(x.cast_unsigned())|(u32::from(y.cast_unsigned())<<16);
 prop_assert_eq!(Vector::from_bytes(word.to_le_bytes()),Vector{x,y});
 }
}
