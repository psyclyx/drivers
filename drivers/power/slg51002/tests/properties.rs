//! Independent arithmetic checks for all channel and timing formats.
use proptest::prelude::*;
use slg51002::{Events, Faults, Mode, Patch, Rail, Slot, regs};

proptest! {
    #[test]
    fn rail_voltage_bounds(index in 0usize..8,lo in any::<u8>(),hi in any::<u8>(),sel in any::<u8>()){
        let r=Rail::ALL[index].range(lo,hi);
        prop_assert_eq!(r.is_some(),lo<=hi);
        let uv=r.and_then(|range|range.list(u16::from(sel)));
        let expected=if index<5{1_200_000+10_000*u32::from(sel)}else{400_000+5000*u32::from(sel)};
        prop_assert_eq!(uv,(lo<=sel&&sel<=hi).then_some(expected));
    }
    #[test]
    fn line_mappings(offset in 0u8..8){
        let n=Mode::Sequence.route(offset).unwrap();
        let m=Mode::SequenceGpio.route(offset).unwrap();
        prop_assert_eq!(n.mask,1u8<<offset);
        prop_assert_eq!(m.mask,n.mask.rotate_left(4));
        prop_assert_eq!(n.register,regs::SYSCTL_MATRIX_CONF_A);
        prop_assert_eq!(m.pad,(offset<4).then_some(offset));
        prop_assert_eq!(Mode::LdoGpio.route(offset).is_some(),offset<4);
    }
    #[test]
    fn adjacent_slots_do_not_corrupt_each_other(index in 0u8..6,old in any::<u8>(),
        up in 0u8..8,down in 0u8..8,max_up in 0u8..4,max_down in 0u8..4){
        let s=Slot{up,down,min_up:0x41,min_down:0x37,max_up,max_down};
        let edits=s.patches(index).unwrap();
        let (addr,mask,bits)=edits[3].fields();
        prop_assert_eq!(addr,0x1912+u16::from(index/2));
        prop_assert_eq!(mask,if index%2==0{0x0f}else{0xf0});
        prop_assert_eq!(bits,(max_up|(max_down<<2))<<(4*(index%2)));
        prop_assert_eq!(edits[3].merge(old)&!mask,old&!mask);
        prop_assert_eq!(edits[0].merge(old)&0x77,up|(down<<4));
    }
    #[test]
    fn no_patch_touches_otp_or_selector(addr in any::<u16>(),bit in 0u8..8){
        if Patch::masked(addr,1<<bit,0).is_ok(){
            prop_assert!(addr<regs::OTP_EVENT&&addr!=regs::SYSCTL_TEST_EN);
            prop_assert!(Rail::ALL.iter().all(|r|r.regs().vsel!=addr&&r.regs().minv!=addr&&r.regs().minv+1!=addr));
        }
    }
    #[test]
    fn event_and_status_have_separate_meanings(triple in any::<[u8;3]>(),index in 0usize..8){
        let mut e=Events{system:regs::HIGH_TEMP,..Events::default()};
        let rail=Rail::ALL[index];
        e.rail(rail,triple);
        let f=e.faults(rail);
        prop_assert_eq!(f.contains(Faults::OVER_CURRENT),triple[0]&!triple[2]&1!=0);
        prop_assert_eq!(f.contains(Faults::OVER_TEMP),triple[1]&3==2);
        prop_assert_eq!(e.voltage_changes&rail.bit()!=0,triple[0]&2!=0);
    }
}
