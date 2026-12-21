//! Four-plane placement, odd dimensions and guard arithmetic.
use hw::{BusAddr, Segment};
use proptest::prelude::*;
use s10b::{Error, Layout, Packing, Plane, Sampling};

#[test]
fn aligned_and_partial_widths() {
    let layout = |w| Layout::new(w, 33, Sampling::Yuv420, Packing::Separate).unwrap();
    let base = layout(64);
    assert_eq!(base.stride, 64);
    assert_eq!(base.auxiliary, 16);
    assert_eq!(
        base.planes,
        [
            Plane {
                high: 3328,
                low: 1024
            },
            Plane {
                high: 1792,
                low: 640
            }
        ]
    );
    for w in 65..=128 {
        assert_eq!(layout(w).auxiliary, 32);
        assert_eq!(layout(w).stride, 128);
    }
}
#[test]
fn single_allocation_and_separate_components() {
    let separate = Layout::new(1920, 1080, Sampling::Yuv420, Packing::Separate).unwrap();
    let single = Layout::new(1920, 1080, Sampling::Yuv420, Packing::Single).unwrap();
    assert_eq!(separate.bytes().unwrap(), single.bytes().unwrap() + 384);
    let n = single.bytes().unwrap();
    let base = BusAddr(1 << 34);
    let [y, c, yl, cl] = single.packed(Segment::new(base, n + 128)).unwrap();
    assert_eq!(y.end(), yl.addr.0);
    assert_eq!(yl.end(), c.addr.0);
    assert_eq!(c.end(), cl.addr.0);
    assert_eq!(cl.end(), base.0 + u64::from(n));
    assert_eq!(
        single.packed(Segment::new(base, n - 1)),
        Err(Error::Mapping)
    );
}
#[test]
fn explicit_overflow_and_empty_rejections() {
    for (w, h, error) in [
        (0, 128, Error::Empty),
        (64, 0, Error::Empty),
        (u32::MAX, 1, Error::Overflow),
        (1, u32::MAX, Error::Overflow),
        (65536, 65536, Error::Overflow),
    ] {
        assert_eq!(
            Layout::new(w, h, Sampling::Yuv422, Packing::Single),
            Err(error)
        );
    }
    let l = Layout::new(32768, 32768, Sampling::Yuv422, Packing::Separate).unwrap();
    let p = l.planes[0];
    assert_eq!(
        p.regions(Segment::new(BusAddr(u64::MAX - 7), u32::MAX)),
        Err(Error::Mapping)
    );
    let l = Layout::new(32768, 65536, Sampling::Yuv422, Packing::Separate).unwrap();
    assert_eq!(l.bytes(), Err(Error::Overflow));
}
proptest! {
    #[test]
    fn complete_layout_matches_wide_math(
        w in prop_oneof![0_u32..100_000,any::<u32>()],
        h in prop_oneof![0_u32..100_000,any::<u32>()],
        full in any::<bool>(),single in any::<bool>()){
        let format=if full{Sampling::Yuv422}else{Sampling::Yuv420};
        let packing=if single{Packing::Single}else{Packing::Separate};
        let data=Layout::new(w,h,format,packing);
        let stride=u128::from(w).next_multiple_of(64);
        let height=u128::from(h).next_multiple_of(16);
        let guard=if single{64}else{256};
        let bytes=|rows|stride*rows*5/4+256+guard;
        let y=bytes(height);
        let c=bytes(if full{height}else{height/2});
        prop_assert_eq!(data.is_ok(),w!=0&&h!=0&&u32::try_from(if single{y+c}else{y}).is_ok());
        if let Ok(l)=data{
            prop_assert_eq!(u128::from(l.planes[0].bytes().unwrap()),y);
            prop_assert_eq!(u128::from(l.planes[1].bytes().unwrap()),c);
            prop_assert_eq!(l.bytes().ok(),u32::try_from(y+c).ok());
        }
    }
    #[test]
    fn packed_bounds(base in any::<u64>(),span in any::<u32>(),y in 1_u32..(1<<30),c in 1_u32..(1<<30)){
        let plane=|n|Plane{high:n,low:n.div_ceil(4)};
        let layout=Layout{stride:0,auxiliary:0,planes:[plane(y),plane(c)]};
        let len=layout.bytes().unwrap();
        let result=layout.packed(Segment::new(BusAddr(base),span));
        prop_assert_eq!(result.is_ok(),len<=span && base.checked_add(u64::from(len)).is_some());
    }
}
