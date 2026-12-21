//! State-of-charge depletion trips and gauge integration.
use proptest::prelude::*;
use qcom_bcl::{
    Invalid,
    soc::{Monitor, depletion},
};
use qcom_qg::charge::{Charge, Curve};

#[test]
fn capacity_notifications() {
    let mut dev = Monitor::new();
    assert_eq!(dev.update(0), Ok(None));
    assert_eq!(dev.set_trip(Some(80)), Ok(true));
    assert_eq!(dev.set_trip(Some(80)), Ok(false));
    let curve = Curve::new(&[(3_200_000, 0), (4_200_000, 10_000)]).unwrap();
    for (uv, event) in [
        (3_410_000, None),
        (3_400_000, Some(80)),
        (3_390_000, Some(81)),
        (3_430_000, None),
    ] {
        let gauge = Charge::new(2_000_000, curve.soc(uv)).unwrap();
        let sample = qcom_qg::Sample {
            voltage_uv: uv,
            current_ua: 175_000,
        };
        let percent = gauge.pack(sample, 25_000).unwrap().percent();
        assert_eq!(dev.update(percent), Ok(event));
    }
    assert_eq!(dev.set_trip(Some(101)), Err(Invalid::Percent(101).into()));
    assert_eq!(dev.trip(), Some(80));
    assert_eq!(dev.update(255), Err(Invalid::Percent(255).into()));
    assert_eq!(dev.reading(), Some(77));
    dev.invalidate();
    assert_eq!(dev.reading(), None);
    assert_eq!(dev.set_trip(None), Ok(false));
    assert_eq!(dev.update(1), Ok(None));
}
proptest! {
    #[test]
    fn thresholds(p in 0..=100u8,high in 0..=100u8){
        let mut dev=Monitor::new();
        dev.set_trip(Some(high)).unwrap();
        prop_assert_eq!(dev.update(p),Ok((p<=100-high).then_some(100-p)));
        prop_assert_eq!(depletion(p),Ok(100-p));
    }
}
