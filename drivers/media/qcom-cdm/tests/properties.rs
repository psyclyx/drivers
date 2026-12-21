//! Descriptor fields, arena sizing and context isolation.
use proptest::prelude::*;
use qcom_cdm::{Arbitration, Config, Fifo, List};
proptest! {
    #[test]
    fn descriptor_bounds(base in 0u64..=0x1_0000_0000,bytes in 0usize..=0x11_0000,tag in any::<u8>(),arb in any::<bool>()){
        let r=List::new(base,bytes,tag,arb);
        prop_assert_eq!(r.is_ok(),base%4==0&&bytes%4==0&&bytes>0&&bytes<=1<<20&&base+bytes as u64<=1<<32);
        if let Ok(list)=r{
            prop_assert_eq!(u64::from(list.base),base);
            prop_assert_eq!(list.bytes(),bytes);
            prop_assert_eq!((list.word>>20)&15,u32::from(arb));
            prop_assert_eq!((list.word>>24)as u8,tag);
        }
    }
    #[test]
    fn independent_contexts(word in any::<u32>()){
        for (i,f) in Fifo::ALL.into_iter().enumerate(){
            prop_assert_eq!(f.tag(word),word.to_le_bytes()[i]);
            prop_assert_eq!(f.pending(word),((word>>(16*(i&1)))as u16)&511);
            prop_assert_eq!(f.bit(),1<<i);
            prop_assert_eq!(f.pending_reg().offset,0x6c+4*(i/2));
        }
    }
    #[test]
    fn depth_and_priority(depths in prop::array::uniform4(0u16..280),slot in 0usize..=0x11_0000,group in any::<u8>(),implicit in any::<bool>()){
        let mut cfg=Config::new(Arbitration::Priority{implicit_wait:implicit},slot);
        cfg.depths=depths;cfg.priority_group=group;
        let slots=depths.iter().copied().map(usize::from).sum::<usize>();
        let valid=slots>0&&depths.iter().all(|&n|n==0||(2..=256).contains(&n))&&slot%4==0&&(12..=1<<20).contains(&slot);
        let result=cfg.bytes();
        prop_assert_eq!(result.is_ok(),valid);
        if let Ok(n)=result{prop_assert_eq!(n,slots*slot);}
        prop_assert_eq!(cfg.core()>>20,u32::from(group));
        prop_assert_eq!((cfg.core()>>16)&3,2*u32::from(implicit));
        for (i,n) in depths.iter().enumerate(){prop_assert_eq!(cfg.reset()&(8<<i)!=0,*n!=0);}
    }
}
