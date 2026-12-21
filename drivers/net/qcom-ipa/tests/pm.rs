//! IPA power clients, timer semantics and ordered provider handoff.
use clock::Demand;
use clock_model::Model as Clock;
use hw::{
    Instant, Kind, NopHal,
    time::{ms, us},
};
use interconnect::Bandwidth;
use interconnect_model::Sink;
use proptest::prelude::*;
use qcom_ipa::{
    Error, Fault, Invalid,
    pm::{Client, DEFERRED, Exception, Group, Level, Manager, Plan, Point, Vote},
};
use sim::{DMA_BASE, FlatRegs, Sim};
#[path = "pm/stack.rs"]
mod stack;
const APP: Client = Client {
    group: Group::Apps,
    passive: false,
    consumers: 0x18,
};
const SYSTEM: Client = Client {
    group: Group::Apps,
    passive: false,
    consumers: 0x20,
};
const MODEM: Client = Client {
    group: Group::Modem,
    passive: true,
    consumers: 0x40,
};
const PEER: Client = Client {
    group: Group::Independent,
    passive: false,
    consumers: 0,
};
const USERS: [Client; 4] = [APP, SYSTEM, MODEM, PEER];
const fn point(hz: u64, lo: u32, hi: u32) -> Point<2> {
    Point {
        hz,
        paths: [Bandwidth::kbps(lo, hi), Bandwidth::kbps(lo + 1, hi + 1)],
    }
}
const TABLE: Plan<'static, 2> = Plan {
    points: [
        point(10_000_000, 10, 20),
        point(40_000_000, 12, 60),
        point(90_000_000, 20, 50),
        point(150_000_000, 40, 130),
    ],
    thresholds: [50, 100, 200],
    exceptions: &[],
    delay: DEFERRED,
};
type Power = Manager<'static, 4, 2>;
fn manager() -> Power {
    Manager::new(TABLE, USERS).unwrap()
}
fn world() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(4), DMA_BASE)
}
fn at(t: u64) -> Instant {
    Instant::ZERO.saturating_add(ms(t))
}
fn loaded() -> Power {
    let mut pm = manager();
    pm.throughput(0, 1000).unwrap();
    pm.throughput(2, 60).unwrap();
    pm.activate(0).unwrap();
    pm.activate(2).unwrap();
    pm
}
fn finish(
    pm: &mut Power,
    h: &Sim<FlatRegs>,
    clock: &mut Clock<u16>,
    paths: &mut [Sink; 2],
) -> Vec<Vote> {
    let mut work = Vec::new();
    while let Some(vote) = pm.pending() {
        work.push(vote);
        assert!(work.len() <= 5);
        match vote {
            Vote::Clock(_) => h.run(pm.clock(&mut (), clock, h, 1)).unwrap(),
            Vote::Path { index, .. } => h
                .run(pm.path(&mut (), &mut paths[index], h, index))
                .unwrap(),
        }
    }
    assert!(pm.settled());
    work
}
#[test]
fn reject_bad_tables_and_consumer_aliases() {
    assert!(Manager::new(TABLE, []).is_err());
    assert!(Manager::new(TABLE, [PEER; 32]).is_err());
    assert!(Manager::new(TABLE, [APP, APP]).is_err());
    for mask in [0, 16, 1 << 31] {
        let exceptions = [Exception {
            clients: mask,
            thresholds: [10; 3],
        }];
        assert!(
            Manager::new(
                Plan {
                    exceptions: &exceptions,
                    ..TABLE
                },
                USERS
            )
            .is_err()
        );
    }
    for hz in [0, 80_000_000] {
        let mut plan = TABLE;
        plan.points[0].hz = hz;
        assert!(Manager::new(plan, USERS).is_err());
    }
    assert!(
        Manager::new(
            Plan {
                delay: ms(0),
                ..TABLE
            },
            USERS
        )
        .is_err()
    );
    assert!(
        Manager::new(
            Plan {
                thresholds: [1, 3, 2],
                ..TABLE
            },
            USERS
        )
        .is_err()
    );
    let mut pm = manager();
    assert_eq!(pm.activate(4), Err(Invalid::Resource.into()));
    assert_eq!(pm.throughput(usize::MAX, 0), Err(Invalid::Resource.into()));
}
#[test]
fn deduplicate_groups_select_first_matching_override_and_wake_once() {
    let overrides = [
        Exception {
            clients: 0b0111,
            thresholds: [50, 60, 70],
        },
        Exception {
            clients: 0b0101,
            thresholds: [10; 3],
        },
    ];
    let mut pm = Manager::new(
        Plan {
            exceptions: &overrides,
            ..TABLE
        },
        USERS,
    )
    .unwrap();
    pm.throughput(0, 900).unwrap();
    pm.throughput(1, 60).unwrap();
    pm.throughput(2, 190).unwrap();
    pm.activate(2).unwrap();
    let only = pm.selection();
    assert_eq!((only.active, only.holding, only.level), (4, 0, Level::Off));
    pm.activate(0).unwrap();
    let pair = pm.selection();
    assert_eq!(
        (pair.throughput, pair.exception, pair.level),
        (60, Some(1), Level::Turbo)
    );
    pm.activate(1).unwrap();
    let users = pm.selection();
    assert_eq!(
        (users.throughput, users.exception, users.level),
        (60, Some(0), Level::Nominal)
    );
    assert_eq!((users.active, users.holding, users.wake), (7, 3, 3));
    assert_eq!(pm.wake_clients(0x58), 5);
    assert_eq!(pm.wake_clients(u32::MAX), 7);
    pm.throughput(3, 50).unwrap();
    pm.activate(3).unwrap();
    assert_eq!(pm.selection().throughput, 110);
    pm.deactivate(2).unwrap();
    assert_eq!(pm.selection().throughput, 50);
    assert_eq!(pm.selection().level, Level::Svs);
}
#[test]
fn deferred_release_reschedule_and_reactivation() {
    let mut pm = loaded();
    pm.defer(0, at(20)).unwrap();
    assert_eq!(pm.deadline(), Some(at(120)));
    pm.defer(0, at(80)).unwrap();
    assert_eq!(pm.tick(at(119)), Ok(0));
    assert_eq!(pm.tick(at(130)), Ok(0));
    assert_eq!(pm.deadline(), Some(at(230)));
    pm.activate(0).unwrap();
    assert_eq!(pm.tick(at(230)), Ok(0));
    assert_eq!(pm.deadline(), None);
    assert_eq!(pm.selection().active, 5);
    pm.defer(0, at(300)).unwrap();
    pm.defer(2, at(310)).unwrap();
    pm.activate(2).unwrap();
    pm.flush().unwrap();
    assert_eq!(pm.selection().active, 4);
    assert_eq!(pm.deadline(), None);
    pm.defer(2, at(400)).unwrap();
    assert_eq!(pm.tick(at(501)), Ok(4));
    assert_eq!(pm.selection().active, 0);
}
#[test]
fn mixed_directions_hold_both_bandwidth_components_across_the_clock_change() {
    let h = world();
    let mut clock = Clock::default();
    let mut paths = Default::default();
    let mut pm = loaded();
    assert!(!pm.settled());
    pm.begin().unwrap();
    let first = finish(&mut pm, &h, &mut clock, &mut paths);
    assert_eq!(first[2], Vote::Clock(Demand::Rate(40_000_000)));
    pm.throughput(2, 100).unwrap();
    assert_eq!(pm.begin().unwrap().level, Level::Nominal);
    let seq = finish(&mut pm, &h, &mut clock, &mut paths);
    assert_eq!(
        seq,
        [
            Vote::Path {
                index: 0,
                bandwidth: Bandwidth::kbps(20, 60)
            },
            Vote::Path {
                index: 1,
                bandwidth: Bandwidth::kbps(21, 61)
            },
            Vote::Clock(Demand::Rate(90_000_000)),
            Vote::Path {
                index: 0,
                bandwidth: Bandwidth::kbps(20, 50)
            },
            Vote::Path {
                index: 1,
                bandwidth: Bandwidth::kbps(21, 51)
            },
        ]
    );
    pm.begin().unwrap();
    assert_eq!(pm.pending(), None);
    pm.deactivate(0).unwrap();
    pm.begin().unwrap();
    assert_eq!(
        finish(&mut pm, &h, &mut clock, &mut paths)[0],
        Vote::Clock(Demand::Off)
    );
    for path in paths {
        assert_eq!(path.accepted.last(), Some(&Bandwidth::ZERO));
    }
}
#[test]
fn provider_faults_and_cancellation_retain_each_step() {
    let h = world();
    let mut pm = loaded();
    let mut clock = Clock::<u16> {
        delay: ms(1),
        ..Clock::default()
    };
    let mut paths: [Sink; 2] = core::array::from_fn(|_| Sink {
        delay: ms(1),
        ..Sink::default()
    });
    pm.begin().unwrap();
    assert_eq!(pm.activate(0), Err(Invalid::Busy.into()));
    assert!(pm.begin().is_err());
    assert!(h.run(pm.clock(&mut (), &mut clock, &h, 1)).is_err());
    assert!(h.run(pm.path(&mut (), &mut paths[1], &h, 1)).is_err());
    for (index, path) in paths.iter_mut().enumerate() {
        let start = pm.pending();
        assert_eq!(h.run_within(us(1), pm.path(&mut (), path, &h, index)), None);
        assert_eq!(pm.pending(), start);
        path.reject = Some(Kind::Timeout);
        assert_eq!(
            h.run(pm.path(&mut (), path, &h, index)),
            Err(Fault::Vote(Kind::Timeout).into())
        );
        assert_eq!(pm.pending(), start);
        h.run(pm.path(&mut (), path, &h, index)).unwrap();
        assert_eq!(path.accepted.len(), 1);
    }
    let start = pm.pending();
    assert_eq!(
        h.run_within(us(1), pm.clock(&mut (), &mut clock, &h, 1)),
        None
    );
    clock.fail = Some((1, Kind::Gone));
    assert_eq!(
        h.run(pm.clock(&mut (), &mut clock, &h, 1)),
        Err(Error::Gone)
    );
    assert_eq!(pm.pending(), start);
    h.run(pm.clock(&mut (), &mut clock, &h, 1)).unwrap();
    assert_eq!(pm.current(), Level::Svs);
    assert!(pm.settled());
    assert_eq!(clock.attempts, [(1, Demand::Rate(40_000_000)); 3]);
}
#[test]
fn shutdown_recovers_partial_path_changes_without_assuming_progress() {
    let h = world();
    for cancel in 0..3 {
        let mut pm = loaded();
        let mut clock = Clock::default();
        let mut paths: [Sink; 2] = Default::default();
        pm.begin().unwrap();
        for (i, p) in paths.iter_mut().take(cancel).enumerate() {
            h.run(pm.path(&mut (), p, &h, i)).unwrap();
        }
        pm.withdraw();
        assert_eq!(pm.pending(), Some(Vote::Clock(Demand::Off)));
        h.run(pm.clock(&mut (), &mut clock, &h, 1)).unwrap();
        pm.withdraw();
        let tail = finish(&mut pm, &h, &mut clock, &mut paths);
        assert_eq!(tail.len(), 2);
        assert_eq!(pm.selection().active, 0);
        for p in paths {
            assert_eq!(p.accepted.last(), Some(&Bandwidth::ZERO));
        }
    }
}
#[test]
fn provider_futures_are_send() {
    let mut pm = loaded();
    let mut p = Sink::default();
    let mut clock = Clock::<u16>::default();
    let mut bus = ();
    {
        let f = pm.path(&mut bus, &mut p, &NopHal, 0);
        hw::testing::assert_send(&f);
        println!("path {}", size_of_val(&f));
    }
    let f = pm.clock(&mut bus, &mut clock, &NopHal, 1);
    hw::testing::assert_send(&f);
    println!("clock {}", size_of_val(&f));
}
proptest! {
 #[test]
 fn compare_to_sorted_reference(rates in proptest::array::uniform16(any::<u32>()),mask in any::<u16>()){
    let mut pm=Manager::new(TABLE,[PEER;16]).unwrap();
    let mut left=Vec::new();
    for (i,rate) in rates.into_iter().enumerate(){
        pm.throughput(i,rate).unwrap();
        if mask&(1<<i)!=0{pm.activate(i).unwrap();left.push(rate);}
    }
    let mut sum=0;
    while left.len()>1{
       left.sort_unstable();
       let a=left.pop().unwrap();
       let b=left.pop().unwrap();
       sum+=u64::from(b);
       left.push(a-b);
    }
    prop_assert_eq!(pm.selection().throughput,sum);
 }
}
