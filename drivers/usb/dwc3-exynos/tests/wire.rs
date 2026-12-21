//! Properties over connector events, revisions and power snapshots.
use dp::alt::Pin;
use dwc3_exynos::{Peripheral, Port, Role, Route, Signals, Topology, Version};
use proptest::prelude::*;
use usb::wire::ch9::Speed;
use usb_pd::typec::Orientation;
proptest! {
    #[test]
    fn roles_and_lane_clamping(h in any::<bool>(),ready in any::<bool>(),d in any::<bool>(),data in any::<bool>(),pin in 0..5u8){
        let pin=match pin{0=>Some(Pin::C),1=>Some(Pin::D),2=>Some(Pin::E),3=>Some(Pin::F),_=>None};
        let s=Signals{host:h,host_ready:ready,device:d,data};
        let route=Route::resolve(Orientation::Cc2,s,Speed::SuperPlus,pin);
        let expected=if data&&ready&&h{Some(Role::Host)}else if data&&d{Some(Role::Device)}else{None};
        prop_assert_eq!(s.role(),expected);
        prop_assert_eq!(route.is_some(),expected.is_some()||pin.is_some());
        if let Some(r)=route{
            prop_assert!(r.validate().is_ok()&&r.pipe());
            let isolated=r.isolated();
            prop_assert_eq!(isolated.is_some(),expected.is_some());
            if let Some(v)=isolated {
                prop_assert!(v.validate().is_ok() && !v.pipe() && v.display.is_none());
                prop_assert_eq!(v.effective().unwrap().maximum, Speed::High);
                prop_assert_eq!(v.orientation,r.orientation);
            }
            let usb=r.effective();
            prop_assert_eq!(usb.map(|u|u.role),expected);
            if let Some(usb)=usb{
                prop_assert_eq!(usb.maximum.is_superspeed(),!matches!(pin,Some(Pin::C|Pin::E)));
            }
        }
    }
    #[test]
    fn version_detection(hi in prop_oneof![Just(0x5533u32),Just(0x3331u32),any::<u32>()],lo in any::<u16>(),n in any::<u32>()){
        let id=hi<<16|u32::from(lo);
        let parsed=Version::parse(id,n);
        let expected=match id>>16{0x5533=>Some(Version::Dwc3(id)),0x3331=>Some(Version::Dwc31(n)),_=>None};
        prop_assert_eq!(parsed,expected);
    }
    #[test]
    fn snapshot_is_order_invariant(events in prop::collection::vec((0..4usize,any::<bool>(),any::<bool>(),any::<bool>()),0..24)){
        let mut a=Topology::EMPTY;
        let mut b=a;
        let item=|(kind,audio,autosuspend,_)|Peripheral{port:[Port::Usb2,Port::Usb3,Port::Billboard,Port::Hub][kind],audio,autosuspend};
        for &d in &events{a.add(item(d),d.3);}
        for &d in events.iter().rev(){b.add(item(d),d.3);}
        prop_assert_eq!(a,b);
        prop_assert_eq!(a.autosuspend(),events.iter().all(|e|e.2));
        prop_assert!(!a.drop_pipe()||a.hs_wake());
    }
}
