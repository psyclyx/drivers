//! Route field disjointness, native word packing and timestamp scaling.
use csi2::{DataType, PacketId};
use proptest::prelude::*;
use qcom_csid::{Crop, Output, Path, Receiver, Route, Timestamp};

proptest! {
    #[test]
    fn raw_path_keeps_full_filter(vc in 0u8..4,dt in 16u8..64,cid in 0u8..4){
        let filter=PacketId::new(vc,DataType::new(dt).unwrap()).unwrap();
        let p=Route::new(filter,Output::Packed).program(Path::Rdi2,cid).unwrap();
        prop_assert_eq!(p.cid(),cid);
        prop_assert_eq!((p.cfg>>16)as u8,filter.di());
        prop_assert_eq!(p.cfg&0xffff,0xf005);
    }

    #[test]
    fn exact_inclusive_pixel_end(x in any::<u16>(),y in any::<u16>(),w in any::<u16>(),h in any::<u16>()){
        let c=Crop{left:x,top:y,width:w,height:h,early_eof:true};
        let ok=w!=0&&h!=0&&u32::from(w)+u32::from(x)<=65536&&u32::from(h)+u32::from(y)<=65536;
        prop_assert_eq!(c.words().is_ok(),ok);
        if let Ok([a,b])=c.words(){
            prop_assert_eq!((a&0xffff,b&0xffff),(u32::from(x),u32::from(y)));
            prop_assert_eq!(((a>>16)+1,(b>>16)+1),(u32::from(x)+u32::from(w),u32::from(y)+u32::from(h)));
        }
    }

    #[test]
    fn timer_scaling_uses_wide_intermediate(t in any::<u64>()){
        let linux=u128::from(t)*10_000/192;
        prop_assert_eq!(Timestamp(t).nanos(),u64::try_from(linux).ok());
    }

    #[test]
    fn threshold_escalation(bits in any::<u32>(),count in any::<u16>(),limit in any::<u8>()){
        let (total,fatal)=Receiver(bits).classify(count,limit);
        prop_assert_eq!(total,count.saturating_add((bits&0x0180_1800).count_ones()as u16));
        prop_assert_eq!(fatal,bits&0x78000!=0||total>u16::from(limit));
    }
}
