//! Discovery and bitfield regression vectors.
use proptest::prelude::*;
use smccc::{Function, Kind, VERSION, Version, Width, feature, owner, version};
use smccc_model::Model;
#[test]
fn discovery() {
    let mut m = Model::default();
    assert_eq!(version(&mut m), Ok(Version::V1_0));
    m.status(0x1234_0001_0001);
    assert_eq!(version(&mut m), Ok(Version::V1_1));
    m.status(0);
    assert_eq!(feature(&mut m, VERSION), Ok(0));
    assert_eq!(m.calls[2], [0x8000_0001, 0x8000_0000, 0, 0, 0, 0, 0, 0]);
    m.vanish();
    assert_eq!(version(&mut m), Err(hw::Kind::Gone));
}
#[test]
fn silicon_calls() {
    let f = Function::new(Kind::Fast, Width::Smc64, owner::SIP, 0x0601).unwrap();
    assert_eq!(f.frame([u64::MAX; 7])[0], 0xc200_0601);
    assert_eq!(f.frame([u64::MAX; 7])[6], u64::MAX);
    assert_eq!(VERSION.frame([u64::MAX; 7])[6], 0xffff_ffff);
}
proptest! {
 #[test]
 fn decode(id:u32){
   if let Some(f)=Function::parse(id){
       prop_assert_eq!(Function::new(f.kind(),f.width(),f.owner(),f.number()),Some(f));
   }else{prop_assert_ne!(id&0x00ff_0000,0);}
 }
}
