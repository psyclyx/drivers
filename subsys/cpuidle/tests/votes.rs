//! Compare arbitrary hotplug and idle histories with a per-CPU reference.
use cpuidle::{Limits, Timing, Tracker, Vote, bit, mask};
use hw::Instant;
use proptest::prelude::*;
#[test]
fn limits() {
    assert!(Tracker::<0>::new(0).is_none());
    assert!(Tracker::<65>::new(1).is_none());
    assert!(Tracker::<63>::new(1 << 63).is_none());
    let mut t = Tracker::<64>::new(u64::MAX).unwrap();
    let v = Vote {
        level: 5,
        limits: Limits::ANY,
    };
    assert!(t.enter(63, v));
    assert_eq!(t.group(1 << 63), Some(v));
    assert_eq!(t.group(0), None);
    assert!(!t.enter(usize::MAX, v));
    assert_eq!(t.exit(64), None);
}
proptest! {
 #[test]
 fn geometry(n in 0usize..80){
 prop_assert_eq!(mask(n).map(u128::from),(n<=64).then_some((1u128<<n)-1));
 prop_assert_eq!(bit(n).map(u128::from),(n<64).then_some(1u128<<n));
 }
 #[test]
 fn budgets(entry_us:u32,exit_us:u32,minimum_us:u32,latency_us:u32,sleep in 0u64..10_000_000_000_000){
 let now=Instant::from_nanos(1000);
 let limits=Limits{wake:Some(Instant::from_nanos(sleep)),latency_us};
 let t=Timing{entry_us,exit_us,minimum_us};
 let budget=(u64::from(entry_us)+u64::from(exit_us)).max(u64::from(minimum_us));
 prop_assert_eq!(t.fits(now,limits),sleep.saturating_sub(1000)>=budget*1000 && exit_us<=latency_us);
 }
 #[test]
 fn history(events in prop::collection::vec((0..3usize,0..9usize,any::<u8>(),any::<u32>(),any::<Option<u64>>(),any::<u8>()),1..48)){
 let mut t=Tracker::<8>::new(255).unwrap();
 let mut online=255;
 let mut votes=[None;8];
 for (action,cpu,level,latency_us,deadline,mask) in events{
 let flag=1u64<<cpu;
 let v=Vote{level,limits:Limits{wake:deadline.map(Instant::from_nanos),latency_us}};
 match action{
 0=>{
 let ok=cpu<8 && online & flag !=0 && votes[cpu].is_none();
 prop_assert_eq!(t.enter(cpu,v),ok);
 if ok{votes[cpu]=Some(v);}
 }
 1=>prop_assert_eq!(t.exit(cpu),votes.get_mut(cpu).and_then(Option::take)),
 _=>{
 let ok=cpu<8 && votes[cpu].is_none();
 prop_assert_eq!(t.set_online(online^flag),ok);
 if ok{online^=flag;}
 }
 }
 let group=u64::from(mask)&online;
 let active:Vec<_>=votes.iter().enumerate().filter(|(i,_)|group & (1<<i)!=0).filter_map(|(_,v)|*v).collect();
 let expected=if group==0||active.len()!=group.count_ones() as usize{None}else{
 Some(Vote{level:active.iter().map(|v|v.level).min().unwrap(),limits:Limits{wake:active.iter().filter_map(|v|v.limits.wake).min(),latency_us:active.iter().map(|v|v.limits.latency_us).min().unwrap()}})};
 prop_assert_eq!(t.group(u64::from(mask)),expected);
 prop_assert_eq!(t.online(),online);
 prop_assert_eq!(t.idle().count_ones() as usize,votes.iter().flatten().count());
 }
 }
}

proptest::proptest! {
#[test]
fn counter_wrap(start:u32,d1:u32,d2:u32,d3:u32,r:u8){
    use cpuidle::exynos::{Counters,Delta};
    let before=Counters{ap_down:start,mif_down:start,early:start,mif_request:r};
    let after=Counters{ap_down:start.wrapping_add(d1),mif_down:start.wrapping_add(d2),early:start.wrapping_add(d3),mif_request:0};
    assert_eq!(after.since(before),Delta{ap_down:d1,mif_down:d2,early:d3,mif_request:r});
}
}
