//! Compare to all available hardware codes, independent of the encoder.
use lm3644::{Flags, Input, Monitor, TempPin, Variant};
use proptest::prelude::*;

proptest! {
    #[test]
    fn current_rounds_down_without_overflow(tt in any::<bool>(),torch in any::<bool>(),
        ua in prop_oneof![0..1_500_001u32,0..360_001u32,any::<u32>()]){
        let v=if tt{Variant::Tt}else{Variant::Base};
        let (base,step,max)=match (tt,torch){
            (_,false)=>(10_900,11_725,1_500_000),
            (false,true)=>(977,1400,179_000),
            (true,true)=>(1954,2800,360_000),
        };
        let expected=(0u8..128).rev().find(|n|base+step*u32::from(*n)<=ua&&ua<=max);
        prop_assert_eq!(v.current_code(torch,ua),expected);
        if let Some(n)=expected{prop_assert!(v.current_ua(torch,n)<=ua);}
    }
    #[test]
    fn timeout_is_an_exact_match(tt in any::<bool>(),duration in 0..2000u16){
        let v=if tt{Variant::Tt}else{Variant::Base};
        let expected=[10u16,20,30,40,50,60,70,80,90,100,150,200,250,300,350,400].iter()
            .position(|n|n*(if tt{4}else{1})==duration);
        prop_assert_eq!(v.timeout_code(duration).map(usize::from),expected);
    }
    #[test]
    fn flag_bytes_and_diagnostic_filter(a in any::<u8>(),b in any::<u8>()){
        let f=Flags::decode(a,b);
        prop_assert_eq!(f.0,u16::from_le_bytes([a,b])&0x1fff);
        prop_assert!(!f.faults().intersects(Flags::TIMEOUT|Flags::TX|Flags::IVFM));
        prop_assert_eq!(f.faults().0,f.0&0x1b7e);
    }
    #[test]
    fn valid_thresholds_only(mv in 0..4000u16){
        let i=Input{monitor:Monitor::Down,threshold_mv:mv,hysteresis:true,uvlo:true};
        let t=TempPin::Thermistor{threshold_mv:mv};
        prop_assert_eq!(i.encode().is_ok(),(2900..=3600).contains(&mv)&&mv%100==0);
        prop_assert_eq!(t.encode().is_ok(),(200..=900).contains(&mv)&&mv%100==0);
    }
}
