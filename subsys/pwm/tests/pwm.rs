//! Checked pulse and envelope inputs.
use proptest::prelude::*;
use pwm::{Pattern, Pulse, Signal};
proptest! {
#[test]
fn rounding(n in 1..=u64::MAX,part in any::<u8>(),ticks in 1..=u16::MAX){
let p=Pulse::ratio(n,u32::from(part),255).unwrap();
let high=(n/255)*u64::from(part)+(n%255)*u64::from(part)/255;
prop_assert_eq!(p.duty_ns,high);
let t=u128::from(p.active(ticks).unwrap());
let ideal=u128::from(high)*u128::from(ticks);
prop_assert!(ideal>=t*u128::from(n)&&ideal<(t+1)*u128::from(n));
}
#[test]
fn steps(percent in proptest::collection::vec(0..102u8,0..40),step_ms in any::<u16>()){
let pattern=Pattern{percent:&percent,step_ms,pause_low:1,pause_high:0,repeat:true,descending:false,alternate:true};
let signal=Signal::Modulated{period_ns:100,pattern};
prop_assert_eq!(signal.valid(),step_ms!=0&&matches!(percent.iter().max(),Some(0..=100)));
}
}
#[test]
fn invalid() {
    assert_eq!(Pulse::ratio(0, 1, 1), None);
    assert_eq!(Pulse::ratio(1, 1, 0), None);
    assert_eq!(Pulse::ratio(1, 3, 2), None);
    assert!(
        !Signal::Fixed(Pulse {
            period_ns: 4,
            duty_ns: 5
        })
        .valid()
    );
    assert!(Signal::Off.valid());
}
