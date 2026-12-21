//! Per-CPU cadence, sparse topology and suspend.
use exynos_wdt::{
    Error, Invalid,
    heartbeat::{Alert, Monitor, Policy, peer},
};
use hw::{
    testing::assert_send,
    time::{Instant, s},
};
use proptest::prelude::*;

const CFG: Policy = Policy {
    sample_seconds: 1,
    opportunities: 3,
    panic: false,
};
const fn at(t: u64) -> Instant {
    Instant::from_nanos(t << 30)
}
#[test]
fn independent_timers() {
    let mut m = Monitor::<9>::new(CFG).unwrap();
    assert_send(&m);
    assert_eq!(m.period(), s(1));
    m.online(2, at(0)).unwrap();
    m.online(8, at(0)).unwrap();
    assert_eq!(m.allowed(), 0x104);
    for t in 1..=11 {
        let event = m.tick(2, at(t)).unwrap();
        assert_eq!(
            event,
            (t == 3).then_some(Alert {
                cpu: 8,
                panic: false,
                last: at(0)
            })
        );
    }
    assert!(m.tick(8, at(12)).unwrap().is_none());
    for t in 12..=15 {
        let event = m.tick(2, at(t)).unwrap();
        assert_eq!(
            event,
            (t == 15).then_some(Alert {
                cpu: 8,
                panic: false,
                last: at(12)
            })
        );
    }
    m.offline(8).unwrap();
    assert!(m.tick(8, at(18)).is_err());
    for t in 16..=60 {
        assert!(m.tick(2, at(t)).unwrap().is_none());
    }
}
#[test]
fn timer_period_and_timestamp_have_different_units() {
    let mut m = Monitor::<2>::new(Policy { panic: true, ..CFG }).unwrap();
    m.online(0, at(0)).unwrap();
    m.online(1, at(0)).unwrap();
    for t in 1..=5 {
        assert!(m.tick(0, at(0) + s(t)).unwrap().is_none());
    }
    let alert = m.tick(0, at(0) + s(6)).unwrap().unwrap();
    assert!(alert.panic);
    assert_eq!(alert.cpu, 1);
}
#[test]
fn suspend_and_online() {
    let mut m = Monitor::<3>::new(Policy {
        opportunities: 1,
        ..CFG
    })
    .unwrap();
    m.online(0, at(0)).unwrap();
    m.online(1, at(0)).unwrap();
    m.offline(0).unwrap();
    m.offline(1).unwrap();
    assert_eq!(m.allowed(), 0);
    m.online(1, at(900)).unwrap();
    m.online(0, at(900)).unwrap();
    assert!(m.tick(1, at(900)).unwrap().is_none());
    assert!(m.tick(1, at(899)).is_err());
    assert!(m.tick(1, at(901)).unwrap().is_some());
    assert!(m.tick(0, at(902)).unwrap().is_none());
    assert!(m.tick(1, at(910)).unwrap().is_none());
    assert!(m.tick(1, at(911)).unwrap().is_some());
}
#[test]
fn bounds() {
    assert!(Monitor::<0>::new(CFG).is_err());
    assert!(Monitor::<65>::new(CFG).is_err());
    assert!(
        Monitor::<64>::new(Policy {
            opportunities: 0,
            ..CFG
        })
        .is_err()
    );
    assert!(
        Monitor::<2>::new(Policy {
            sample_seconds: u32::MAX,
            ..CFG
        })
        .is_err()
    );
    let mut m = Monitor::<64>::new(CFG).unwrap();
    assert_eq!(m.online(64, at(0)), Err(Error::Invalid(Invalid::Cpu)));
    assert_eq!(m.offline(255), Err(Error::Invalid(Invalid::Cpu)));
    assert!(m.tick(64, at(0)).is_err());
    assert_eq!(peer(1u64 << 63 | 1, 63), Some(0));
    assert_eq!(peer(1u64 << 63 | 1, 0), Some(63));
}
proptest! {
    #[test]
    fn sparse(mask in any::<u64>(),cpu in 0..64u8){
        let allowed=mask|(1<<cpu);
        let expected=(1..64).map(|n|(cpu+n)%64).find(|&n|allowed&(1<<n)!=0);
        prop_assert_eq!(peer(allowed,cpu),expected);
    }
}
