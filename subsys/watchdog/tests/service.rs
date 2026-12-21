//! Conversion limits and CPU liveness.
use core::time::Duration;
use proptest::prelude::*;
use watchdog::{Round, Watchdog, duration, ticks};
struct Test(bool);
impl Watchdog for Test {
    type Error = hw::Kind;
    fn ping(&mut self, _: &(impl hw::Barrier + ?Sized)) -> Result<(), Self::Error> {
        if self.0 {
            Err(hw::Kind::Device)
        } else {
            Ok(())
        }
    }
}
#[test]
fn one_service_per_round() {
    let mut r = Round::new(91, 0xff, 0x63, true);
    r.acknowledge(90, u64::MAX, true);
    assert_eq!(r.missing(), 0x9c);
    assert!(r.needs_user());
    r.acknowledge(91, 0x9c, false);
    let mut w = Test(true);
    assert_eq!(r.service(&mut w, &hw::NopHal), Ok(false));
    r.acknowledge(91, 0, true);
    assert_eq!(r.service(&mut w, &hw::NopHal), Err(hw::Kind::Device));
    w.0 = false;
    assert_eq!(r.service(&mut w, &hw::NopHal), Ok(true));
    assert_eq!(r.service(&mut w, &hw::NopHal), Ok(false));
}
proptest! {
#[test]
fn duration_roundtrip(n in any::<u32>(),hz in 1..=1_000_000_000u32){
let d=duration(n,hz).unwrap();
prop_assert_eq!(ticks(d,hz),Some(n));
if n>0{prop_assert_eq!(ticks(d.checked_sub(Duration::from_nanos(1)).unwrap(),hz),Some(n-1));}
}
#[test]
fn missing(online in any::<u64>(),idle in any::<u64>(),response in any::<u64>()){
let mut r=Round::new(7,online,idle,false);
r.acknowledge(7,response,false);
prop_assert_eq!(r.missing(),online&!(idle|response));
}
}
#[test]
fn invalid() {
    assert_eq!(duration(1, 0), None);
    assert_eq!(ticks(Duration::MAX, 0), None);
    assert_eq!(ticks(Duration::MAX, u32::MAX), None);
}
