//! Contiguous free segments within a mapped trace ring.
use coresight_trbe::{Caps, Errata, Page, Window};
use proptest::prelude::*;
proptest! {
    #[test]
    fn aligned_capture(cells in 1usize..=64, a in 0usize..=11,granule in 0usize..3,head in any::<u16>(),fraction in any::<u16>(),first in any::<bool>(),last in any::<bool>()){
        let page=[Page::K4,Page::K16,Page::K64][granule];
        let bytes=cells * page as usize;
        let offset=usize::from(head)%bytes;
        let reserve=(((bytes-offset) as u64)*u64::from(fraction)/65535)as usize;
        let mut errata=Errata::NONE;
        if first{errata|=Errata::OVERWRITE;}
        if last{errata|=Errata::OVERRUN;}
        let cfg=Caps{midr:0,alignment:1<<a,flag:false,errata};
        let va=0xffff_8000_0000_0000;
        if let Ok(l)=(Window{offset,bytes:reserve}).layout(cfg,va,bytes,page){
            prop_assert_eq!(l.base%(page as u64),0);
            prop_assert_eq!(l.limit%(page as u64),0);
            prop_assert_eq!(l.write%(cfg.alignment as u64),0);
            prop_assert_eq!(l.write-va,(offset+l.padding)as u64);
            prop_assert_eq!(l.limit-va,(offset+l.padding+l.capacity)as u64);
            prop_assert!(l.reserved<=reserve);
            prop_assert_eq!(l.padding+l.capacity+usize::from(last)*page as usize,l.reserved);
            if first{prop_assert!(l.base>=va+offset as u64 && l.write-l.base>=256);}
        }
    }
}
