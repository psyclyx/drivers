//! Clock relations including wrapped arithmetic and signed offsets.
use aoc_command::clock::{Clock, Stamp};
use proptest::prelude::*;
#[test]
fn counter_boundaries() {
    assert!(Clock::new(0, 0).is_none());
    let c = Clock::new(20, 3).unwrap();
    assert_eq!(c.checked(20), Some(0));
    assert_eq!(c.checked(25), Some(1));
    assert_eq!(c.boundary(1), Some(23));
    assert_eq!(c.checked(19), None);
    assert_eq!(c.wrapping(19), u64::MAX / 3);
    let c = Clock::new((-3_i64).cast_unsigned(), 4).unwrap();
    assert_eq!(c.signed_offset(), -3);
    assert_eq!(c.checked(5), Some(2));
    assert_eq!(c.boundary(0), None);
    assert_eq!(c.boundary(1), Some(1));
    assert_eq!(c.checked(u64::MAX), None);
    assert_eq!(c.wrapping(u64::MAX), 0);
    assert_eq!(c.boundary(1 << 62), None);
    let c = Clock::new(1 << 63, 2).unwrap();
    assert_eq!(c.signed_offset(), i64::MIN);
    assert_eq!(c.checked(0), Some(1 << 62));
    assert_eq!(c.checked(1 << 63), None);
    assert_eq!(c.wrapping(1 << 63), 0);
}
#[test]
fn nearby_readings() {
    let c = Clock::new(10, 4).unwrap();
    let t = c.correlate(90, 1500).unwrap();
    assert_eq!(
        t,
        Stamp {
            ticks: 20,
            host_ns: 1500
        }
    );
    assert_eq!(t.to_host(18, 2_000_000), Some(500));
    assert_eq!(t.to_host(31, 2_000_000), Some(7000));
    assert_eq!(t.to_host(0, 2_000_000), None);
    assert_eq!(t.to_host(u64::MAX, 2_000_000), None);
    assert_eq!(t.to_host(20, 0), None);
    assert_eq!(
        Stamp {
            ticks: 0,
            host_ns: u64::MAX
        }
        .to_host(1, 1),
        None
    );
    assert_eq!(
        Stamp {
            ticks: u64::MAX,
            host_ns: 1000
        }
        .to_host(u64::MAX - 1, 1_000_000),
        Some(0)
    );
}
#[test]
fn signed_host_offsets() {
    let stamp = |ticks, host_ns| Stamp { ticks, host_ns };
    assert_eq!(stamp(1, 0).host_offset(0), None);
    assert_eq!(stamp(7, 2_300_000_000).host_offset(3), Some(-33_333_333));
    assert_eq!(stamp(1 << 63, 0).host_offset(1_000_000_000), Some(i64::MIN));
    assert_eq!(
        stamp(0, (1 << 63) - 1).host_offset(1_000_000_000),
        Some(i64::MAX)
    );
    assert_eq!(stamp(0, 1 << 63).host_offset(1_000_000_000), None);
    assert_eq!(stamp(u64::MAX, u64::MAX).host_offset(1), None);
    // Even when absolute hub time exceeds u64, a small offset still fits.
    assert_eq!(stamp(1 << 63, u64::MAX).host_offset(500_000_000), Some(-1));
}
proptest! {
    #[test]
    fn absolute_offsets(ticks in any::<u64>(),host_ns in any::<u64>(), hz in 1..=u32::MAX){
        let hub=u128::from(ticks)*1_000_000_000/u128::from(hz);
        let delta=i128::from(host_ns)-i128::try_from(hub).unwrap();
        let stamp=Stamp{ticks,host_ns};
        prop_assert_eq!(stamp.host_offset(hz),i64::try_from(delta).ok());
    }
    #[test]
    fn linux_and_checked(system in any::<u64>(),raw in any::<u64>(),divider in 1..=u32::MAX){
        let c=Clock::new(raw,divider).unwrap();
        let linux=system.wrapping_sub(raw)/u64::from(divider);
        prop_assert_eq!(c.wrapping(system),linux);
        let delta=i128::from(system)-i128::from(raw.cast_signed());
        prop_assert_eq!(c.checked(system),u64::try_from(delta).ok().map(|n|n/u64::from(divider)));
        if let Some(t)=c.checked(system){
            prop_assert_eq!(t,linux);
            if let Some(start)=c.boundary(t){
                prop_assert!(start<=system&&system-start<u64::from(divider));
            }
        }
    }
}
