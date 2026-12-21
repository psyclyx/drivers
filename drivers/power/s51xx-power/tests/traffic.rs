//! CPIF arrival and delayed-work windows, classes and retained votes.
use hw::{Instant, time::ms};
use proptest::prelude::*;
use s51xx_power::{
    Policy, Speed,
    traffic::{Measure, Meter, Protocol, Queues, Rule, Step, Timing, Traffic},
};

const TIMING: Timing = Timing {
    trigger_min_ms: 2,
    trigger_max_ms: 5,
    monitor_ms: 10,
    hold_ms: 20,
    idle_ms: 40,
    stop_mbps: 1,
};
const STEPS: [Step<u8>; 2] = [
    Step {
        raise: 5,
        lower_mbps: 3,
        value: 2,
    },
    Step {
        raise: 15,
        lower_mbps: 10,
        value: 3,
    },
];
fn t(ms_: u64) -> Instant {
    Instant::ZERO + ms(ms_)
}
fn meter() -> Meter {
    Meter::new(t(0), TIMING).unwrap()
}
fn rule(measure: Measure) -> Rule<'static, u8> {
    Rule::new(1, &STEPS, Protocol::All, measure).unwrap()
}

#[test]
fn arrival_and_periodic_windows_keep_distinct_counters() {
    let mut m = meter();
    let mut tcp = [0; 500];
    tcp[0] = 0x45;
    tcp[2..4].copy_from_slice(&500u16.to_be_bytes());
    tcp[9] = 6;
    let mut udp = [0; 750];
    udp[0] = 0x60;
    udp[4..6].copy_from_slice(&710u16.to_be_bytes());
    udp[6] = 44;
    udp[40] = 17;
    udp[43] = 8;
    m.packet(&tcp[..]);
    assert_eq!(m.sample(t(1), Queues::default()).trigger, None);
    m.packet(&udp[..]);
    m.packet(&[9; 250][..]);
    let burst = m.sample(t(2), Queues::default());
    assert_eq!(
        burst.trigger,
        Some(Traffic {
            total: 6,
            tcp: 2,
            udp: 3,
            other: 1
        })
    );
    assert_eq!(burst.statistics, None);
    assert_eq!(
        burst.speed(Policy {
            threshold: 4,
            hysteresis: 1
        }),
        Some(Speed::Maximum)
    );
    m.add(1, 1000);
    assert_eq!(m.deadline(), t(10));
    let monitor = m.sample(t(10), Queues::default());
    assert_eq!(monitor.trigger, None);
    assert_eq!(monitor.speed(Policy::LINUX), None);
    assert_eq!(
        monitor.statistics,
        Some(Traffic {
            total: 2,
            tcp: 0,
            udp: 0,
            other: 1
        })
    );
    assert_eq!(m.deadline(), t(20));
    assert_eq!(
        m.sample(t(12), Queues::default()).trigger,
        Some(Traffic::default())
    );
}
#[test]
fn rate_jump_sustained_hold_and_stepwise_reduction() {
    let mut m = meter();
    let mut r = rule(Measure::Rate);
    let mut udp = Rule::new(
        true,
        &[Step {
            raise: 10,
            lower_mbps: 4,
            value: false,
        }],
        Protocol::Udp,
        Measure::Rate,
    )
    .unwrap();
    m.add(6, 15 * 250);
    let now = m.sample(t(2), Queues::default());
    assert_eq!(r.update(now), Some(3));
    assert_eq!(udp.update(now), None);
    assert_eq!(r.level(), 2);
    assert_eq!(r.update(m.sample(t(10), Queues::default())), None);
    m.add(17, 10 * 250);
    let keep = m.sample(t(12), Queues::default());
    assert_eq!(r.update(keep), None);
    assert_eq!(udp.update(keep), Some(false));
    for at in [20, 30] {
        assert_eq!(r.update(m.sample(t(at), Queues::default())), None);
        assert_eq!(r.target(), 3);
    }
    assert_eq!(r.update(m.sample(t(40), Queues::default())), Some(2));
    assert_eq!(r.update(m.sample(t(50), Queues::default())), None);
    assert_eq!(r.update(m.sample(t(60), Queues::default())), Some(1));
    assert_eq!(r.reset(), None);
    assert_eq!(udp.reset(), Some(true));
}
#[test]
fn queue_pressure_precedes_rate_and_inactivity_releases_all() {
    let mut m = meter();
    let mut network = rule(Measure::Backlog);
    let mut downlink = rule(Measure::Downlink);
    let mut dit = rule(Measure::Dit);
    let q = Queues {
        backlog: 15,
        downlink: 5,
        dit: 4,
    };
    let now = m.sample(t(0), q);
    assert_eq!(network.update(now), Some(3));
    assert_eq!(downlink.update(now), Some(2));
    assert_eq!(dit.update(now), None);
    for at in [10, 20, 30, 40] {
        let keep = m.sample(t(at), q);
        assert!(!keep.idle);
        assert_eq!(network.update(keep), None);
        assert_eq!(downlink.update(keep), None);
        assert_eq!(network.level().max(downlink.level()), 2);
    }
    let release = m.sample(t(50), Queues::default());
    assert!(release.idle);
    assert_eq!(network.update(release), Some(1));
    assert_eq!(downlink.update(release), Some(1));
    let retry = m.sample(
        t(51),
        Queues {
            dit: 17,
            ..Queues::default()
        },
    );
    assert_eq!(dit.update(retry), Some(3));
}
#[test]
fn reject_malformed_tables_and_window_bounds() {
    for timing in [
        Timing {
            trigger_min_ms: 0,
            ..TIMING
        },
        Timing {
            trigger_max_ms: 1,
            ..TIMING
        },
        Timing {
            monitor_ms: 0,
            ..TIMING
        },
    ] {
        assert!(Meter::new(t(0), timing).is_err());
    }
    let invalid = Step {
        raise: 3,
        lower_mbps: 4,
        value: 42,
    };
    for list in [
        &[][..],
        &[invalid][..],
        &[STEPS[0], STEPS[0]],
        &[STEPS[1], STEPS[0]],
        &[STEPS[0]; 11],
    ] {
        assert!(Rule::new(0, list, Protocol::All, Measure::Rate).is_err());
    }
    assert!(Rule::new(1, &[invalid], Protocol::Other, Measure::Downlink).is_ok());
}
proptest! {
    #[test]
    fn arbitrary_arrivals_do_not_escape_the_table(input in proptest::collection::vec((0u64..64,any::<u32>(),0u32..20),1..48)){
        let mut m=meter();
        let mut rate=rule(Measure::Rate);
        let mut q=rule(Measure::Downlink);
        let mut now=0;
        for (elapsed,bytes,depth) in input{
            now+=elapsed;
            m.add(6,u64::from(bytes));
            let sample=m.sample(t(now),Queues{downlink:depth,..Queues::default()});
            for r in [&mut rate,&mut q] {
                let old=r.level();
                let transition=r.update(sample);
                prop_assert_eq!(transition.is_some(),old!=r.level());
                prop_assert_eq!(r.target(),[1,2,3][r.level()]);
                prop_assert!(sample.idle||old<=r.level()+1);
            }
            prop_assert!(q.level()>=STEPS.partition_point(|s|s.raise<=depth));
        }
    }
    #[test]
    fn saturated_counters_have_independent_rates(first in any::<u64>(),next in any::<u64>()){
        let mut m=meter();
        m.add(6,first);m.add(17,next);
        let rate=m.sample(t(2),Queues::default()).trigger.unwrap();
        prop_assert_eq!(rate.total,first.saturating_add(next)/250);
        prop_assert_eq!(rate.tcp,first/250);
        prop_assert_eq!(rate.udp,next/250);
    }
}
