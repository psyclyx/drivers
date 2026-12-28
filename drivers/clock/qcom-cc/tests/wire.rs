//! Fraction rounding, MND packing and reserved settings.
use proptest::prelude::*;
use qcom_cc::{tree::Frequency, wire::Multiplier};
#[test]
fn rejects_invalid() {
    assert!(
        Frequency {
            sel: 8,
            ..Frequency::XO
        }
        .config()
        .is_err()
    );
    assert!(
        Frequency {
            hid: 32,
            ..Frequency::XO
        }
        .config()
        .is_err()
    );
    assert!(
        Frequency {
            m: 3,
            n: 2,
            ..Frequency::XO
        }
        .config()
        .is_err()
    );
    assert!(
        Frequency {
            m: 1,
            n: 256,
            ..Frequency::XO
        }
        .counters(8, 1, 2)
        .is_err()
    );
    assert!(Frequency::decode(1, 8, 0x2000, 0, 12).is_err());
    assert!(Multiplier::for_rate(0).is_err());
    assert!(
        Multiplier {
            l: u32::MAX,
            alpha: 0
        }
        .rate()
        .is_err()
    );
}
proptest! {
#[test]
fn counter_roundtrip(m in 1u16..1000,div in 2u16..60,hid in 0u8..32,sel in 0u8..8){
let base=Frequency{hz:0,m,n:m*div,hid,sel};
let encoded=base.counters(16,1,2).unwrap().unwrap();
let parsed=Frequency::decode(600_000_000,16,base.config().unwrap(),encoded.m,encoded.n).unwrap();
prop_assert_eq!(parsed,Frequency{hz:base.output(600_000_000).unwrap(),..base});
prop_assert_eq!((!encoded.d)&0xffff,u32::from(base.n));
}
#[test]
fn quantize(hz in 1u32..=3_300_000_000){
let factor=Multiplier::for_rate(hz).unwrap();
let actual=factor.rate().unwrap();
prop_assert!(actual>=hz&&actual-hz<293);
}
}

proptest! {
    #[test]
    fn floor_of_sdcc_tables(max in 0u32..430_000_001, sd in any::<bool>()){
        use qcom_cc::{Block,tree::Kind,gcc::{GCC_SDCC1_APPS_CLK_SRC as CARD,GCC_SDCC2_APPS_CLK_SRC as SD}};
        let id=if sd{SD}else{CARD};
        let Kind::Root(r)=Block::Gcc.clock(id).unwrap().kind else {unreachable!()};
        let rates=r.rates.iter().map(|f|f.hz);
        prop_assert_eq!(Block::Gcc.table_floor(id,max).ok(),rates.filter(|rate|*rate<=max).max());
    }
}
proptest! {
    /// A canoe multiplier never exceeds the request, misses it by less than
    /// one step and leaves the calibration factors above L alone.
    #[test]
    fn taycan_factor(hz in 249_600_000u32..=2_500_000_000) {
        let m = qcom_cc::wire::Multiplier::below(hz).unwrap();
        prop_assert!(m.l <= 0xffff);
        let real = m.rate().unwrap();
        prop_assert!(real <= hz && hz - real <= 293);
    }
}
