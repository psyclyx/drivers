//! Independent counter, frequency and policy invariants.
use clock::PairPlan;
use gs_ppc::{
    Counts, Delay, Limits, Point, Policy, Request,
    governor::{bounded, load},
    wire::{covers, select},
};
use proptest::prelude::*;
proptest! {
    #[test]
    fn arithmetic(busy:u64, total:u64, rate:u32, current:u32){
        let ideal=(u128::from(busy)*1000).checked_div(u128::from(total)).map(|n|u32::try_from(n).unwrap_or(u32::MAX));
        prop_assert_eq!(load(busy,total),ideal);
        let base=u64::from(current);
        let expected=u64::from(rate).clamp(base/2,base*2);
        prop_assert_eq!(u64::from(bounded(rate,current)),expected);
        let plan=Request{memory:current,internal:rate};
        prop_assert_eq!(plan.khz(),[current,rate]);
    }

    #[test]
    fn rollover(first:[u32;3],count:[u32;3]){
        let start=Counts{ccnt:first[0], pmcnt0:first[1],pmcnt1:first[2]};
        let offset=|i:usize| (u64::from(first[i])+u64::from(count[i])) as u32;
        let end=Counts{ccnt:offset(0),pmcnt0:offset(1),pmcnt1:offset(2)};
        let diff=end.since(start);
        prop_assert_eq!([diff.ccnt,diff.pmcnt0,diff.pmcnt1],count);
    }

    #[test]
    fn partition(values:[u32;4],events:[u32;4],widths:[usize;4],n:usize){
        let size:u128=widths.iter().map(|&k|k as u128).sum();
        prop_assert_eq!(covers(&widths,n),widths.iter().all(|&k|k>0) && size==n as u128);
        let counts:[Counts;4]=core::array::from_fn(|i|Counts{ccnt:i as u32,pmcnt0:events[i],pmcnt1:values[i]});
        let out=select([2,2],&counts).unwrap();
        for (g,chunk) in counts.as_chunks::<2>().0.iter().enumerate(){
            let expected=chunk.iter().max_by_key(|c|c.pmcnt1).unwrap();
            prop_assert_eq!(out[g].index,expected.ccnt as usize);
            prop_assert_eq!(out[g].count,*expected);
        }
    }

    #[test]
    fn qos(rate:u32, minimum:u32, maximum:u32, ms:u32, low in 1..=u32::MAX/2){
        let limits=Limits{minimum,maximum};
        let khz=limits.clamp(rate);
        prop_assert!(khz<=maximum);
        prop_assert!(khz>=minimum.min(maximum));
        prop_assert_eq!(limits.clamp(khz),khz);
        let rounded=Delay{khz:0,ms}.duration_ms();
        prop_assert!(rounded>=u64::from(ms)&&rounded-u64::from(ms)<10&&rounded.is_multiple_of(10));
        let levels=[Point{memory:2*low,internal:4},Point{memory:low,internal:1}];
        let policy=Policy{levels:&levels,bus:Some(0),..Policy::<1>::LINUX};
        prop_assert_eq!(policy.internal(rate),if rate<=low{1}else{4});
    }
}
