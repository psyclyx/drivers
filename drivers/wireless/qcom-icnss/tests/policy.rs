//! Wide arithmetic oracles for firmware-provided memory ranges.
use proptest::prelude::*;
use qcom_icnss::{Msa, Permissions, Thresholds, policy::psf_voltage};
use qmi::wlfw::{Diagnostic, Region, Regions};

proptest! {
    #[test]
    fn subrange_inclusive_start_exclusive_end(base in any::<u64>(), length in any::<u32>(),offset in any::<u32>(),size in any::<u32>(),shift in 0..16u8){
        let g=1u32<<shift;
        let base=base&!u64::from(g-1);
        let length=length&!(g-1);
        let offset=offset&!(g-1);
        let size=size&!(g-1);
        let msa=Msa{base,size:length,permissions:Permissions::Assign(g)};
        let r=Region{address:base.wrapping_add(u64::from(offset)),size,secure:false};
        let expected=size!=0 && u128::from(base)+u128::from(length)<=u128::from(u64::MAX)
            && u64::from(offset)+u64::from(size)<=u64::from(length);
        prop_assert_eq!(msa.contains(r),expected);
    }
    #[test]
    fn pairwise_overlaps(a in 0..64u64,b in 0..64u64,x in 1..64u32,y in 1..64u32){
        let msa=Msa{base:0,size:128,permissions:Permissions::Fixed};
        let list=Regions::new(&[Region{address:a,size:x,secure:false},Region{address:b,size:y,secure:true}]).unwrap();
        let page_a=a..a+u64::from(x);
        let page_b=b..b+u64::from(y);
        let overlap=page_a.into_iter().any(|addr|page_b.contains(&addr));
        prop_assert_eq!(msa.accepts(&list),!overlap);
    }
    #[test]
    fn hang_extent(size in any::<u32>(),offset in any::<u32>(),length in 0..800u16){
        let msa=Msa{base:1,size,permissions:Permissions::Fixed};
        let actual=msa.hang(Diagnostic{offset:Some(offset),length:Some(length)});
        let model=(1..=400).contains(&length) && u64::from(offset)+u64::from(length)<=u64::from(size);
        prop_assert_eq!(actual.is_some(),model);
    }
    #[test]
    fn voltage_trips(low in any::<u32>(), high in any::<u32>(),guard in any::<u32>(),uv in any::<u32>()){
        let t=Thresholds{low,high,guard};
        let result=t.sample(uv);
        prop_assert_eq!(result.is_some(),uv!=0 && low!=0 && u64::from(low)+u64::from(guard)<u64::from(high));
        if let Some(b)=result{
            prop_assert!(b.low.is_none_or(|v|v<=uv));
            prop_assert!(b.high.is_none_or(|v|v>=uv));
        }
    }
}
#[test]
fn charge_boundaries() {
    let mut prev = 0;
    for pc in 1..=100 {
        let uv = psf_voltage(pc).unwrap();
        assert!(uv >= prev);
        prev = uv;
    }
    assert_eq!(psf_voltage(0), None);
    assert_eq!(psf_voltage(101), None);
}
