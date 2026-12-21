//! Traffic arithmetic and fault encoding.
use proptest::prelude::*;
use qcom_cpas::{Bandwidth, Clock, Merge, SlaveFault};
proptest! {
    #[test]
    fn frontend_precedence(d in prop_oneof![Just(0u32),any::<u32>()], p in prop_oneof![Just(0u32),any::<u32>()]){
        let expected=(d == 0).then_some(p == 0);
        prop_assert_eq!(qcom_cpas::Tfe2::from_words(d,p).pixel_pipe(),expected);
    }
    #[test]
    fn captured_fault(raw in any::<[u32;8]>()){
        let f=SlaveFault{words:raw,control:0,valid:true};
        prop_assert_eq!(f.user() as u32,raw[6]);
        prop_assert_eq!((f.user()>>32)as u32,raw[7]);
        prop_assert_eq!(f.address() as u32,raw[4]);
        prop_assert_eq!((f.address()>>32)as u32,raw[5]&0xffff);
        prop_assert_eq!(f.path(),raw[2] as u16);
        prop_assert_eq!(f.info_valid(),raw[0]&1!=0);
        prop_assert_eq!(f.size(),((raw[0]>>11)&7)as u8);
    }
    #[test]
    fn memory_never_interleaves(a in any::<[u32;3]>(),b in any::<[u32;3]>()){
        let rate=|[camera,average,peak]:[u32;3]|Bandwidth{camera:camera.into(),average:average.into(),peak:peak.into()};
        let normal=rate(a).plus(rate(b),Merge::Sum).unwrap();
        let dual=rate(a).plus(rate(b),Merge::Interleave).unwrap();
        prop_assert_eq!(normal.average,dual.average);
        prop_assert_eq!(normal.peak,dual.peak);
        prop_assert_eq!(normal.camera-dual.camera,u64::from(b[0]).div_ceil(2));
    }
    #[test]
    fn clock_ceil(need in any::<u64>(),width in 1u32..=1024,margin in 0u16..=100,min in any::<u64>()){
        let c=Clock{width,margin,minimum:min};
        let n=u128::from(need);
        let scaled=n+n*u128::from(margin)/100;
        let rate=c.rate(need,1);
        prop_assert_eq!(rate.is_ok(),scaled<=u128::from(u64::MAX));
        if let Ok(hz)=rate{
            let required=scaled.max(u128::from(min)).max(1);
            prop_assert_eq!(u128::from(hz),required.div_ceil(u128::from(width)));
        }
    }
    #[test]
    fn normalize_and_merge(v in any::<[u64;3]>()){
        let b=Bandwidth{camera:v[0],average:v[1],peak:v[2]};
        let n=b.normalized();
        prop_assert_eq!(n.normalized(),n);
        prop_assert_eq!(n.camera==0,n.average==0);
        prop_assert_eq!(Bandwidth::ZERO.plus(n,Merge::Sum).unwrap(),n);
    }
}
