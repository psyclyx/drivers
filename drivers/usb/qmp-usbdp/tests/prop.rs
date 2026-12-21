//! Symbolic counterparts in src/proofs.rs.
use core::time::Duration;
use hw::Reg;
use proptest::prelude::*;
use qmp_usbdp::{Drive, Level, Link, Mode, Orientation, Rate, Wake, Write};

const RATES: [Rate; 4] = [Rate::Rbr, Rate::Hbr, Rate::Hbr2, Rate::Hbr3];

proptest! {
    #[test]
    fn usb_isolation(offset in 0usize..0x3100) {
        let entry=Write{reg:Reg::new(offset),value:0,delay:Duration::ZERO};
        let ok=offset.trailing_zeros()>=2 && [(0x1000,0x19fc),(0x1c0c,0x1cd4),(0x1ce0,0x1d60),(0x1da8,0x1df8),(0x1e0c,0x1e14)].iter().any(|&(a,b)|(a..=b).contains(&offset));
        prop_assert_eq!(entry.valid(),ok);
    }
    #[test]
    fn wake_ignores_unrelated_bits(old:u32,index in 0usize..3){
        let mode=[Wake::SuperSpeed,Wake::Receiver,Wake::HostIdle][index];
        prop_assert_eq!(mode.autonomous(old),old&!0x13|[3,17,0][index]);
    }
    #[test]
    fn route_and_clocks(idx in 0usize..4,reverse:bool,wide:bool) {
        let mode=[Mode::Usb,Mode::Dp,Mode::UsbDp,Mode::ExternalDp][idx];
        prop_assert_eq!((mode.bits(),mode.held(),mode.dp_lanes(),mode.usb()),[(1,3,0,true),(2,12,4,false),(3,0,2,true),(3,0,0,true)][idx]);
        let link=Link{rate:RATES[idx],lanes:if wide{4}else{2}};
        let orientation=if reverse {Orientation::Reverse}else{Orientation::Normal};
        prop_assert_eq!(orientation.port(),2+u32::from(reverse));
        prop_assert_eq!(link.mux(orientation),(0x65|(u32::from(wide||reverse)<<3)|(u32::from(wide||!reverse)<<4),0x5c-(u32::from(reverse)<<4)));
        let clocks=link.rate.clocks();
        prop_assert_eq!(clocks.link,[162,270,540,810][idx]*1_000_000);
        prop_assert_eq!(u64::from(clocks.link)*10,u64::from(clocks.pixel)*[6,2,4][usize::from(clocks.div)]);
    }
    #[test]
    fn drive_uses_maxima_across_the_active_lanes(index in 0usize..4, levels in proptest::collection::vec((0u8..5,0u8..5),0..6)) {
        let requests=levels.iter().map(|&(swing,pre)|Level{swing,pre}).collect::<Vec<_>>();
        let high=levels.iter().fold((0,0),|(s,p),&(v,e)|(s.max(v),p.max(e)));
        let result=Drive::for_lanes(RATES[index],&requests);
        prop_assert_eq!(result.is_some(),[1,2,4].contains(&levels.len()) && high.0+high.1<=3);
        if let Some(drive)=result {
            prop_assert_eq!(Some(drive),Drive::for_lanes(RATES[index],&[Level{swing:high.0,pre:high.1}]));
            prop_assert_eq!((drive.voltage&0xe0,drive.emphasis&0xe0),(32,32));
        }
    }
}
