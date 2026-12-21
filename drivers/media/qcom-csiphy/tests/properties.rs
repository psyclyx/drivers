//! Lane, tuning and event properties.
use csi2::{Lanes, Phy};
use proptest::prelude::*;
use qcom_csiphy::{Band, Input, Irq};
proptest! {
    #[test]
    fn secure_words_match_techpack_assignment(index in 0u8..8, order in prop::collection::vec(0u8..4,1..5), phase in any::<bool>()){
        let phy=if phase{Phy::Cphy}else{Phy::Dphy};
        if let Some(lanes)=Lanes::new(phy,&order){
            let mut assignment=lanes.assignment();
            let mut local=0u32;
            for _ in 0..lanes.count(){
                local|=1u32<<(assignment&15);
                assignment>>=4;
            }
            let low=local<<((index%4)*8+if phase{0}else{3});
            let expected=(index<6).then_some(u64::from(low)<<if index<4{0}else{32});
            prop_assert_eq!(qcom_csiphy::secure::lane_mask(index,lanes),expected);
        }
    }
    #[test]
    fn physical_bits_are_disjoint(order in prop::collection::vec(0u8..4,1..5),trios in any::<bool>()){
        let phy=if trios{Phy::Cphy}else{Phy::Dphy};
        if let Some(lanes)=Lanes::new(phy,&order){
            let input=Input{lanes,data_rate:1,settle:6};
            let bits=input.enable(false).unwrap();
            prop_assert_eq!(bits.count_ones(),order.len()as u32+u32::from(!trios));
            for n in order{prop_assert_ne!(bits&(1<<(2*n+u8::from(trios))),0);}
        }
    }

    #[test]
    fn band_matches_threshold(rate in 1u64..=11_000_000_000){
        let band=Band::for_rate(rate);
        prop_assert_eq!(band.is_ok(),rate<=10_260_000_000);
        if let Ok(b)=band{prop_assert_eq!(b.divider(),1+u8::from(rate<=7_980_000_000)+u8::from(rate<=5_700_000_000));}
    }

    #[test]
    fn irq_merge_monotonic(a in any::<[u8;11]>(),b in any::<[u8;11]>()){
        let mut v=Irq{status:a};
        v.merge(Irq{status:b});
        for (i,w) in v.status.into_iter().enumerate(){prop_assert_eq!(w,a[i]|b[i]);}
    }
}
