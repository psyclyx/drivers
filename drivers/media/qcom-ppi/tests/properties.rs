//! Bridge fields and unknown status bits.
use csi2::{Lanes, Phy};
use proptest::prelude::*;
use qcom_ppi::{Irq, wire};
proptest! {
    #[test]
    fn fifo_bits_only(raw in any::<u32>()){
        let f=Irq(raw);
        prop_assert_eq!(f.overflows(),(raw>>1)as u8&7);
        prop_assert_eq!(f.overflows()!=0,f.intersects(Irq::ERRORS));
    }
    #[test]
    fn order_does_not_change_enable(count in 1usize..=3,trio in any::<bool>()){
        let phy=if trio{Phy::Cphy}else{Phy::Dphy};
        let a=Lanes::new(phy,&[0,1,2][..count]).unwrap();
        let b=Lanes::new(phy,&[2,1,0][..count]).unwrap();
        prop_assert_eq!(wire::module(a),wire::module(b));
    }
}
