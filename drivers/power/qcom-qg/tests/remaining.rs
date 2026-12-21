//! Power observations and QG remaining-time reporting.
use hw::{Instant, time::s};
use proptest::prelude::*;
use qcom_qg::{
    Invalid, Sample,
    remaining::{Estimator, Reading, Remaining, usable_mah},
    soc::{Power, Status},
};
use qcom_qg_model::RECORD;
const USB: Power = Power {
    connected: true,
    status: Status::Charging,
    ..Power::UNPLUGGED
};
const SAMPLE: Reading = Reading {
    sample: Sample {
        voltage_uv: 4_000_000,
        current_ua: -2_000_000,
    },
    percent: 50,
    capacity_mah: 4000,
    resistance_mohm: 100,
    float_uv: 4_400_000,
    termination_ma: 200,
    adaptive: false,
};
fn at(seconds: u64) -> Instant {
    Instant::ZERO + s(seconds)
}

#[test]
fn discharge_power_and_capacity_units() {
    let mut t = Estimator::new(Instant::ZERO, false);
    let mut r = SAMPLE;
    r.sample.current_ua = 1_000_000;
    assert_eq!(t.next(), Some(at(5)));
    assert_eq!(t.sample(at(4), Power::UNPLUGGED, r), Ok(None));
    assert_eq!(
        t.sample(at(5), Power::UNPLUGGED, r),
        Ok(Some(Remaining::Empty(s(6260))))
    );
    assert_eq!(t.next(), Some(at(15)));
    let mut record = RECORD;
    record.ocv = 4_000_000;
    assert_eq!(record.available_uw(3_200_000, 100), Some(25_600_000));
    assert_eq!(record.available_uw(3_200_000, 0), None);
    assert_eq!(record.available_uw(4_200_000, 100), Some(0));
    assert_eq!(usable_mah(4_001_999, 9750), Some(3900));
    assert_eq!(usable_mah(999, 10_000), None);
    assert_eq!(usable_mah(u32::MAX, 10_000), None);
}
fn settled() -> Estimator {
    let mut t = Estimator::new(Instant::ZERO, false);
    t.power(at(1), USB).unwrap();
    assert_eq!(t.next(), Some(at(36)));
    for i in 36..45 {
        assert_eq!(t.sample(at(i), USB, SAMPLE), Ok(None));
        assert_eq!(t.next(), Some(at(i + 1)));
    }
    assert_eq!(
        t.sample(at(45), USB, SAMPLE),
        Ok(Some(Remaining::Full(s(5612))))
    );
    assert_eq!(t.next(), Some(at(55)));
    t
}
#[test]
fn slope_clamping_and_early_polls() {
    let mut t = settled();
    let lower = Reading {
        percent: 99,
        ..SAMPLE
    };
    for (time, seconds) in [(54, 5612), (55, 5612), (65, 5572), (106, 5490)] {
        assert_eq!(
            t.sample(at(time), USB, lower),
            Ok(Some(Remaining::Full(s(seconds))))
        );
    }
    assert_eq!(t.sample(at(105), USB, SAMPLE), Err(Invalid::State.into()));
    // A larger prediction can still only fall by the slowest allowed slope.
    assert_eq!(
        t.sample(at(126), USB, SAMPLE),
        Ok(Some(Remaining::Full(s(5488))))
    );
    assert_eq!(
        t.sample(
            at(136),
            USB,
            Reading {
                percent: 100,
                ..SAMPLE
            }
        ),
        Ok(Some(Remaining::Full(s(0))))
    );
    assert_eq!(t.next(), None);
    t.power(at(137), Power::UNPLUGGED).unwrap();
    assert_eq!(t.next(), Some(at(142)));
}
#[test]
fn current_jump_clears_only_current_then_disconnect_clears_both() {
    let mut t = settled();
    let mut r = SAMPLE;
    r.sample.current_ua = -800_000;
    for second in 55..65 {
        assert_eq!(
            t.sample(at(second), USB, r),
            Ok(Some(Remaining::Full(s(5612))))
        );
        assert_eq!(t.next(), Some(at(second + 1)));
    }
    assert_eq!(t.sample(at(65), USB, r), Ok(Some(Remaining::Full(s(5610)))));
    assert_eq!(t.next(), Some(at(75)));
    r.sample.current_ua = 1_000_000;
    assert_eq!(t.sample(at(66), Power::UNPLUGGED, r), Ok(None));
    assert_eq!(
        t.sample(at(71), Power::UNPLUGGED, r),
        Ok(Some(Remaining::Empty(s(6260))))
    );
}

proptest! {
    #[test]
    fn full_soc_scaling(
        capacity in prop_oneof![0u32..=70_000_000, any::<u32>()],
        bp in prop_oneof![0u16..=10_000, any::<u16>()]
    ){
        let input=u64::from(capacity/1000)*u64::from(bp);
        match usable_mah(capacity,bp) {
            None=>prop_assert!(bp>10_000 || !(10_000..655_360_000).contains(&input)),
            Some(value)=>{
                prop_assert!(bp<=10_000);
                prop_assert!(value>0 && u32::from(value)<=capacity/1000);
                let lower=u64::from(value)*10_000;
                prop_assert!(lower<=input && input<lower+10_000);
            }
        }
    }

    #[test]
    fn extreme_samples_are_bounded(ua in any::<i32>(),uv in any::<u32>(),volt in 1u32..,capacity in 1u16..,res in any::<u16>(),term in any::<u16>(),percent in 0u8..100,adaptive in any::<bool>()){
        let r=Reading{sample:Sample{current_ua:ua,voltage_uv:uv},percent,capacity_mah:capacity,resistance_mohm:res,termination_ma:term,float_uv:volt,adaptive};
        let mut t=Estimator::new(Instant::ZERO,true);
        for _ in 0..10{
            let time=t.next().unwrap();
            t.sample(time,USB,r).unwrap();
            prop_assert!(t.next().is_some_and(|d|d>time));
        }
        let late=Instant::from_nanos(u64::MAX-1_000_000);
        let reply=t.sample(late,USB,r).unwrap();
        prop_assert!(matches!(reply,Some(Remaining::Full(_))));
        prop_assert!(t.next().is_none_or(|v|v>late));
    }
}
