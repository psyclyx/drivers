//! Independent encodings for Trusty FIDs, FF-A and page descriptors.
use hw::{BusAddr, NopHal, Segment, dma::HostDma};
use proptest::prelude::*;
use trusty::{Request, Transfer, Trusty};
use trusty_smc::{
    Config, Controller, ffa,
    shared::{Cursor, Role, Shared, nice, priority},
    wire::Call,
};
proptest! {
#[test]
fn fragments(count in any::<u32>(),pos in any::<u32>()){
let expected=u32::try_from(64+u64::from(count)*16).ok().filter(|_|count!=0);
prop_assert_eq!(ffa::size(count),expected);
if let Some(total)=expected{
let offset=pos& !4095;
prop_assert_eq!(ffa::fragment(total,offset),total.checked_sub(offset).filter(|v|*v!=0).map(|v|v.min(4096)));
}
}
#[test]
fn legacy_attr(page in 0..(1u64<<36),ro in any::<bool>(),inner in any::<bool>()){
let addr=page*4096;
let s=Segment::new(BusAddr(addr),4096);
prop_assert!(ffa::valid(s));
let id=Config::LINUX.legacy(s,Transfer{read_only:ro,inner,..Transfer::SHARED}).unwrap();
let expect=0x00ff_0000_0000_0403|addr|if inner{768}else{0}|if ro{128}else{0};
prop_assert_eq!(id.0,expect);
}
#[test]
fn notify(api in 0..=5u32,dev in any::<u32>(),notify in any::<u32>()){
let call=Call::request(api,Request::kick(dev,notify));
let (dev,notify)=(u64::from(dev),u64::from(notify));
let expect=if api<3{[0x3200_0018,dev,notify,0,0,0,0,0]}else{[0x3c00_0003,0x3200_0019,dev,notify,0,0,0,0]};
prop_assert_eq!(call.frame(),expect);
}
#[test]
fn priority_bands(v in any::<i8>()){
let expected=match v{..= -20=>-20,10.. =>10,_=>0};
prop_assert_eq!(nice(priority(v)),expected);
}
#[test]
fn missed(get in any::<u32>(),unread in any::<u32>(),order in 0..31u8){
let size=1u32<<order;
let alloc=get.wrapping_add(unread);
let first=Cursor{get}.overrun(alloc,size);
prop_assert_eq!(first,if unread>size{Some(get.wrapping_add(unread-size))}else{None});
}
}
#[test]
fn futures() {
    let page = |pa| HostDma::new([0; 4096], BusAddr(pa));
    let mut t = Controller::<_, _, 4>::new(
        smccc_model::Model::default(),
        page(0),
        page(4096),
        Config::LINUX,
    );
    let mut area = Shared::new(page(8192), Role::Log);
    {
        let f = t.call(&NopHal, Request::NOP);
        hw::testing::assert_send(&f);
        println!("call {}", size_of_val(&f));
    }
    {
        let f = area.start(&mut t, &NopHal);
        hw::testing::assert_send(&f);
        println!("register {}", size_of_val(&f));
    }
    {
        let f = area.stop(&mut t, &NopHal);
        hw::testing::assert_send(&f);
        println!("unregister {}", size_of_val(&f));
    }
}
