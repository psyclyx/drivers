//! Property checks against independent field and comparator calculations.
use coresight_etm::{
    Caps, Filter, Match, Point,
    regs::{ETE, ETMV4},
};
use proptest::prelude::*;

proptest! {
    #[test]
    fn architecture_fields(id in any::<[u32;6]>(),minor in 0u32..16,ete in any::<bool>()){
        let arch=if ete{ETE}else{ETMV4};
        if let Ok(c)=Caps::decode(arch | minor<<16,id,0x10,true){
            let n=(id[4]>>16)&15;
            let expected=if n==0&&(ete||minor>=3){0}else{2*(n+1)};
            prop_assert_eq!(u32::from(c.resources.selectors),expected);
            prop_assert_eq!(u32::from(c.resources.processors),((id[3]>>28)&7)|(((id[3]>>12)&3)<<3));
            prop_assert!(c.resources.pairs<=8 && c.resources.counters<=4 && c.id_bits<=7);
        }
    }

    #[test]
    fn start_stop_masks(stop in any::<u16>(),count in 1usize..=16){
        let points:[Point;16]=core::array::from_fn(|i|Point{address:0x1000+(i as u64)*4,context:Match::Any,stop:stop&(1<<i)!=0});
        let selected=Filter::Points{points:&points[..count],started:false}.selection(8,0,0).unwrap();
        let mask=(1u32<<count)-1;
        prop_assert_eq!(selected.points,(mask&u32::from(!stop))|((mask&u32::from(stop))<<16));
        prop_assert!(!selected.started);
    }
}
