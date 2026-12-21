//! Cross-check interval and bitmap arithmetic against wider or simpler oracles.
use exynos_pcie::{Aperture, Pending, Region, wire::group};
use proptest::prelude::*;

proptest! {
    #[test]
    fn address_translation_never_wraps(base in any::<u64>(),target in any::<u64>(),size in any::<u64>(),offset in any::<u64>(),length in any::<u64>()){
        let window=Region{base,target,size};
        let address=base.wrapping_add(offset);
        let bound=1u128<<64;
        let valid=length!=0&&u128::from(base)+u128::from(size)<=bound&&u128::from(target)+u128::from(size)<=bound
           &&u128::from(offset)+u128::from(length)<=u128::from(size);
        let got=window.translate(address,length);
        prop_assert_eq!(got,valid.then(||target+offset));
        if let Some(out)=got{prop_assert_eq!(window.inverse().translate(out,length),Some(address));}
    }
    #[test]
    fn interval_overlap_is_symmetric(a in any::<u64>(),b in any::<u64>(),x in any::<u32>(),y in any::<u32>()){
        let l=Aperture{base:a,size:u64::from(x)};
        let r=Aperture{base:b,size:u64::from(y)};
        prop_assert_eq!(l.overlaps(r),r.overlaps(l));
        prop_assert_eq!(l.overlaps(l),l.end().is_some());
        prop_assert!(!l.contains(r)||l.overlaps(r));
    }
    #[test]
    fn allocation_finds_first_free_group(mask in any::<u32>(),power in 0..=5u32){
        let count=1u8<<power;
        let expected=(0..32u8).step_by(usize::from(count)).find(|&i|(i..i+count).all(|x|mask&(1<<x)==0));
        prop_assert_eq!(group(mask,count),expected);
    }
    #[test]
    fn pending_iteration_emits_exactly_set_bits(banks in any::<[u32;8]>()){
        let pending=Pending{banks};
        let got:Vec<_>=pending.vectors().collect();
        let expected:Vec<_>=(0..=255).filter(|&v|pending.contains(v)).collect();
        prop_assert_eq!(got,expected);
    }
}
