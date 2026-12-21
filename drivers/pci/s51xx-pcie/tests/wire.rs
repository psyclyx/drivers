//! Doorbell and MSI coding properties.
mod common;
use common::world_with;
use hw::MsiMsg;
use proptest::prelude::*;
use s51xx_pcie::{Doorbell, wire};
use s51xx_pcie_model::ModelConfig;

proptest! {
    #[test]
    fn mapping(base in any::<u64>(), power in 4u32..31,offset in any::<u32>()){
        let size=1u64<<power;
        let base=base&!(size-1);
        let off=u64::from(offset)&(size-4);
        let map=Doorbell::new(base,size,base+off);
        if base!=0&&base.checked_add(size).is_some(){
            let db=map.unwrap();
            prop_assert_eq!(u64::from(db.offset()),off);
            prop_assert!(db.matches(base as u32|4,(base>>32) as u32));
            prop_assert_eq!(db.physical(base),Some(base+off));
            prop_assert!(!db.matches(base as u32|1,0));
            prop_assert!(Doorbell::new(base,size,base+size).is_err());
            prop_assert!(Doorbell::new(base,size,base+off+2).is_err());
        }else{prop_assert!(map.is_err());}
    }
    #[test]
    fn notification(number in any::<u16>()){
        prop_assert_eq!(wire::encode(number).0,u32::from(number)|0x1_0000);
    }
    #[test]
    fn vectors(log in 1u8..=4, index in 0u8..=32, data in any::<u16>()){
        let count=1u8<<log;
        let base=MsiMsg{address:0x1_2050_0000,data:u32::from(data)&!u32::from(count-1)};
        let (s,mut d,c)=world_with(ModelConfig{log_vectors:log,msi:base,..ModelConfig::default()});
        s.run(d.start(&s,&c)).unwrap();
        let route=d.irq_handle().unwrap();
        let msg=s.with_device(|m,_|m.message(index));
        prop_assert_eq!(msg,route.message(index));
        prop_assert_eq!(msg.and_then(|m|route.take_irq(m)).map(s51xx_pcie::Irq::index),(index<count).then_some(index));
    }
}
