//! Independent models of ICE revision and request metadata.
mod common;

use common::*;
use hw::Mmio;
use proptest::prelude::*;
use qcom_ice::{Context, Profile, Version, size_mask};
use qcom_ice_model::{HOST, ModelConfig};

proptest! {
    #[test]
    fn decode_version(v:u32){
        let [major,minor,a,b]=v.to_be_bytes();
        let got=Version::decode(v);
        prop_assert_eq!(got.is_ok(),major>=3);
        if let Ok(ver)=got{
            prop_assert_eq!(ver,Version{major,minor,step:u16::from_be_bytes([a,b])});
            prop_assert_eq!(ver.has_fuses(),major!=3 || minor<2);
        }
    }
    #[test]
    fn legal_unit_sizes(n in 0u32..=100_000){
        let expected=(0..8).find(|i|512u32<<i==n).map(|i|1u8<<i);
        prop_assert_eq!(size_mask(n),expected);
    }
    #[test]
    fn first_match(sizes in prop::collection::vec(any::<u8>(),0..40), shift in 0u8..8, slot:u8,count:u8,table:u8){
        let cfg=ModelConfig{config_count:count,table,capabilities:sizes.iter().map(|d|0x30000 | u32::from(*d)<<8).collect(),..ModelConfig::default()};
        let (s,_)=world_with(cfg);
        let got=Profile::discover(&s.mmio().window(HOST));
        prop_assert_eq!(got.is_ok(),sizes.iter().any(|v|*v!=0));
        if let Ok(p)=got{
            prop_assert_eq!(p.slots(),1+u16::from(count));
            prop_assert_eq!(p.table_offset(),u16::from(table)*256);
            let expected=sizes.iter().position(|v|v & (1<<shift)!=0).filter(|_|slot<=count);
            prop_assert_eq!(p.binding(slot,512u32<<shift).ok().map(|b|usize::from(b.capability)),expected);
        }
    }
    #[test]
    fn dun_range(shift in 0u8..8, units in 0u32..=65535, dun in prop_oneof![any::<u64>(),(0u64..100_000).prop_map(|n|u64::MAX-n), (0u64..100_000).prop_map(|n|u64::from(u32::MAX)-n)],short:bool){
        let (s,_)=world_with(ModelConfig{capabilities:vec![0x3ff00],..ModelConfig::default()});
        let profile=Profile::discover(&s.mmio().window(HOST)).unwrap();
        let max=if short{u64::from(u32::MAX)}else{u64::MAX};
        let context=Context{slot:0,data_unit:512u32<<shift,dun};
        let length=units*context.data_unit;
        let expected=units>0 && u128::from(dun)+u128::from(units)<=u128::from(max)+1;
        prop_assert_eq!(profile.check_io(context,length,max).is_ok(),expected);
    }
}
