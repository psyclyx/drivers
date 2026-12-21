//! Linux decimal Mb/s and address geometry.
use hw::{Instant, time::ms};
use proptest::prelude::*;
use s51xx_power::{Monitor, Policy, Sample, Speed, memory::Region};

#[test]
fn hysteresis_boundaries() {
    let p = Policy::LINUX;
    for (v, target) in [
        (0, Some(Speed::Minimum)),
        (500, Some(Speed::Minimum)),
        (501, None),
        (600, None),
        (601, Some(Speed::Maximum)),
    ] {
        assert_eq!(p.target(v), target);
    }
    assert!(Monitor::new(Instant::ZERO, 0, 100).is_err());
    assert!(Monitor::new(Instant::ZERO, 101, 100).is_err());
}
#[test]
fn early_and_stale_samples() {
    let mut m = Monitor::new(Instant::ZERO, 10, 100).unwrap();
    let p = Policy::LINUX;
    m.add(125_000);
    assert_eq!(m.sample(Instant::ZERO + ms(5), p), None);
    m.add(875_000);
    assert_eq!(
        m.sample(Instant::ZERO + ms(10), p),
        Some(Sample {
            mbps: 800,
            target: Some(Speed::Maximum)
        })
    );
    m.add(u64::MAX);
    assert_eq!(m.sample(Instant::ZERO + ms(111), p), None);
    assert_eq!(m.sample(Instant::ZERO + ms(121), p).unwrap().mbps, 0);
}

proptest! {
    #[test]
    fn rate(bytes in any::<u64>(),elapsed in 1u32..=u32::MAX){
        let mut m=Monitor::new(Instant::ZERO,1,u32::MAX).unwrap();
        m.add(bytes);
        let value=m.sample(Instant::ZERO+ms(u64::from(elapsed)),Policy::LINUX).unwrap();
        prop_assert_eq!(u128::from(value.mbps),u128::from(bytes)*8/(1000*u128::from(elapsed)));
    }
    #[test]
    fn page_window(start in any::<u32>(),count in any::<u16>(),bits in any::<u8>()){
        let base=u64::from(start)*4096;
        let len=u64::from(count)*4096;
        let r=Region::identity(base,len);
        let ok=bits>0&&bits<=64&&len>0&&u128::from(base)+u128::from(len)<=1u128<<bits;
        prop_assert_eq!(r.valid(4096,bits),ok);
        prop_assert_eq!(r.valid(0,bits),false);
    }
    #[test]
    fn hysteresis(low in any::<u32>(),band in any::<u32>(),sample in any::<u64>()){
        let p=Policy{threshold:low,hysteresis:band};
        let speed=p.target(sample);
        prop_assert_eq!(speed==Some(Speed::Maximum),sample>u64::from(low)+u64::from(band));
        prop_assert_eq!(speed==Some(Speed::Minimum),sample<=u64::from(low));
    }
}
