//! Raw slot geometry, blanking ranges and topology.
use csi2::{Lanes, Phy, Raw};
use proptest::prelude::*;
use qcom_tpg::{Blanking, Config, Pattern, Slot};
proptest! {
    #[test]
    fn packets_fit(n in 0usize..6,width in any::<u16>(),height in any::<u16>(),v in any::<u8>()){
        let raw=[Raw::Bits6,Raw::Bits8,Raw::Bits10,Raw::Bits12,Raw::Bits14,Raw::Bits16][n];
        let slot=Slot{width,height,raw,pattern:Pattern::User(v)};
        let result=slot.words();
        prop_assert_eq!(result.is_ok(),(1..16384).contains(&height)&&raw.word_count(u32::from(width)).is_some());
        if let Ok([size,dt,payload])=result{
            prop_assert_eq!((size>>16)as u16,width);
            prop_assert_eq!(size as u16,height);
            prop_assert_eq!(dt,u32::from(raw.dt().bits()));
            prop_assert_eq!(payload>>16,n as u32);
            prop_assert_eq!((payload>>4)as u8,v);
        }
    }
    #[test]
    fn blanking_fields(h in 0u16..8192,v in 0u16..8192){
        let r=Blanking{horizontal:h,vertical:v,vbi:0}.word();
        prop_assert_eq!(r.is_ok(),h<4096&&v<4096);
        if let Ok(word)=r{prop_assert_eq!(word&4095,u32::from(h));prop_assert_eq!(word>>12,u32::from(v));}
    }
    #[test]
    fn source_fields(index in 0u8..64, vc in 0u8..32, n in 1usize..=4){
        let cfg=Config::new(index,Lanes::new(Phy::Dphy,&[0,1,2,3][..n]).unwrap(),vc,
            Slot{width:8,height:2,raw:Raw::Bits8,pattern:Pattern::Bars});
        let r=cfg.plan();
        prop_assert_eq!(r.is_ok(),index<32&&vc<16);
        if let Ok(p)=r{prop_assert_eq!(p.ctrl,7|((n as u32-1)<<4));prop_assert_eq!(p.mux,1<<index);}
    }
}
