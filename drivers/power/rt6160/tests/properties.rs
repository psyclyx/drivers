//! Independent voltage, control and status checks.
use proptest::prelude::*;
use rt6160::{Faults, Settings, Status, Voltage};

proptest! {
    #[test]
    fn lowest_supported_voltage(lo in 1_900_000..5_300_000u32,width in 0..50_000u32){
        let hi=lo+width;
        let expected=(0u8..128).map(|v|2_025_000+u32::from(v)*25_000).find(|v|(lo..=hi).contains(v));
        prop_assert_eq!(Voltage::within(lo,hi).ok().map(Voltage::uv),expected);
    }
    #[test]
    fn register_masks_and_physical_bank_order(c in any::<u8>(),a in any::<u8>(),s in any::<u8>(),low in any::<bool>()){
        let v=Settings::decode(c,a,s);
        let f=v.fields(low);
        prop_assert_eq!(f[0],(1,0x0b,c&0x0b));
        prop_assert_eq!(f[1],(if low{5}else{4},127,s&127));
        prop_assert_eq!(f[2],(if low{4}else{5},127,a&127));
        let us=v.ramp.delay(v.active,v.suspend).as_micros();
        let rate=u128::from(v.ramp.uv_per_us());
        prop_assert_eq!(us,(u128::from((a&127).abs_diff(s&127))*25_000).div_ceil(rate));
    }
    #[test]
    fn status_bits(v in any::<u8>()){
        let s=Status::decode(v);
        prop_assert_eq!(s.raw,v);
        prop_assert_eq!(s.faults.contains(Faults::OVER_TEMP),v&0x12!=0);
        prop_assert_eq!(s.faults.is_empty(),v.trailing_zeros()>=5);
    }
}
