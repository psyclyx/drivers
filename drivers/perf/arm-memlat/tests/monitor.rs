//! Programmed counters, sample windows, idle and client policies.
mod common;
use arm_memlat::{
    Cache, Cadence, Config, Controller, Events, Fault, Invalid, Point, Policy, Rule, State, Table,
    Writeback, aggregate,
};
use arm_memlat_model::{Injection, Level, Port, Work, events};
use arm_pmu::{Config as Bank, Controller as Pmu, regs};
use common::{curve, interval, policy, traffic, world};
use hw::{
    Instant, Kind,
    time::{ms, ns, us},
};
#[test]
fn local_tick() {
    let s = world(1_200_000_000);
    let mut pmu = Pmu::new(Port(s.mmio()), Bank::CORE);
    pmu.start(&s).unwrap();
    let mut c = Controller::new(Config {
        ticks: 2,
        timeout_us: 10,
        ..Config::periodic(events(true, 0xa2))
    });
    c.start(&mut pmu, &s).unwrap();
    s.advance(us(10));
    assert_eq!(c.tick(&mut pmu, s.now()), Ok(None));
    s.advance(us(2));
    s.with_device(|d, _| traffic().emit(d, 0xa2, Level::User));
    let a = c.tick(&mut pmu, s.now()).unwrap().unwrap();
    assert_eq!(a.delta.cycles, 14_400);
    assert_eq!(a.delta.l3, Some(999));
    assert_eq!(c.latest(), Some(a));
    s.advance(ns(999));
    assert_eq!(c.poll(&mut pmu, s.now()), Ok(None));
    assert!(a.fresh(s.now(), 1));
    s.advance(us(11));
    assert!(!a.fresh(s.now(), 11));
    let b = c.tick(&mut pmu, s.now()).unwrap().unwrap();
    assert_eq!(b.elapsed_us, 11);
    assert_eq!(b.delta.cycles, 14_398);
    assert_eq!(b.delta.l3, Some(0));
    assert_eq!(c.poll(&mut pmu, a.end), Err(Invalid::Timestamp.into()));
    c.stop(&mut pmu, &s).unwrap();
    assert_eq!(c.latest(), None);
}
#[test]
fn two_governors() {
    let a = interval(true, 1_200_000_000, traffic());
    let b = interval(
        true,
        800_080_000,
        Work {
            l3: 500,
            ..traffic()
        },
    );
    let table = curve(Rule::FloorKhz);
    let l3 = policy(true, Cache::L3, table);
    let l2 = policy(true, Cache::L2, table);
    let result = l3.evaluate(a).unwrap();
    assert_eq!(result.ratio, 10);
    assert_eq!(result.stall_bp, 3333);
    assert_eq!(result.core_khz, 1_200_000);
    assert_eq!(result.target, 1_000_000);
    assert_eq!(l3.evaluate(b).unwrap().target, 0);
    assert_eq!(l2.evaluate(b).unwrap().target, 1_000_000);
    let mut c = b;
    c.idle = 2;
    assert_eq!(aggregate([(l3, Some(b)), (l2, Some(c)), (l3, None)]), Ok(0));
    let base = Table::new(
        Rule::FloorKhz,
        &[Point {
            khz: 200_000,
            target: 250_000,
        }],
    )
    .unwrap();
    let standby = Policy {
        base: Some(base),
        ..l3
    };
    assert_eq!(standby.evaluate(b).unwrap().target, 250_000);
    assert_eq!(
        aggregate([(standby, Some(b)), (l2, Some(a))]),
        Ok(1_000_000)
    );
    assert_eq!(standby.evaluate(c).unwrap().target, 0);
}
#[test]
fn writeback_and_compute() {
    let a = interval(
        false,
        800_999_000,
        Work {
            l3: 1,
            stall: 1,
            ..traffic()
        },
    );
    let mut p = policy(false, Cache::L3, curve(Rule::CeilingMhz));
    assert_eq!(p.evaluate(a).unwrap().target, 0);
    p.filter.as_mut().unwrap().writeback = Some(Writeback {
        floor: 8000,
        ratio: 10_000,
    });
    let d = p.evaluate(a).unwrap();
    assert_eq!(d.writeback_bp, 8000);
    assert_eq!(d.target, 1_000_000);
    let mut b = a;
    b.delta.access = Some(0);
    assert_eq!(p.evaluate(b).unwrap().target, 0);
    b.delta.access = None;
    assert_eq!(p.evaluate(b), Err(Invalid::Events.into()));
    p.filter = None;
    assert_eq!(p.evaluate(b).unwrap().target, 1_000_000);
    p.filter = Some(arm_memlat::Filter::qcom(Cache::L2, false));
    b.delta.stall = None;
    assert_eq!(p.evaluate(b).unwrap().stall_bp, 10_000);
    b.delta.cycles = 0;
    assert_eq!(p.evaluate(b).unwrap().target, 0);
}
#[test]
fn handoff_failures() {
    let s = world(1_000_000);
    let mut pmu = Pmu::new(Port(s.mmio()), Bank::CORE);
    pmu.start(&s).unwrap();
    let mut c = Controller::new(Config::periodic(events(false, 0x2a)));
    s.with_device(|m, _| m.inject(Some(Injection::RejectWrite(regs::pmevtyper(2).unwrap()))));
    assert_eq!(
        c.start(&mut pmu, &s),
        Err(Fault::Counter(Kind::Device).into())
    );
    assert_eq!(c.state(), State::Starting);
    assert_eq!(pmu.used(), 0x8000_0003);
    c.start(&mut pmu, &s).unwrap();
    assert_eq!(pmu.used(), 0x8000_003f);
    s.advance(us(10));
    s.with_device(|d, _| d.inject(Some(Injection::Reject(regs::pmevcntr(4).unwrap()))));
    assert!(c.tick(&mut pmu, s.now()).is_err());
    assert_eq!(c.latest(), None);
    s.advance(us(5));
    assert_eq!(c.tick(&mut pmu, s.now()).unwrap().unwrap().delta.cycles, 15);
    s.with_device(|d, _| d.inject(Some(Injection::Reject(regs::pmevcntr(2).unwrap()))));
    assert!(c.stop(&mut pmu, &s).is_err());
    assert_eq!(c.state(), State::Stopping);
    assert_eq!(pmu.used(), 0x8000_0007);
    c.stop(&mut pmu, &s).unwrap();
    assert_eq!(pmu.used(), 0);
}
#[test]
fn idle() {
    let s = world(2_000_000);
    let mut pmu = Pmu::new(Port(s.mmio()), Bank::CORE);
    pmu.start(&s).unwrap();
    let mut c = Controller::new(Config::periodic(events(true, 0x2a)));
    c.start(&mut pmu, &s).unwrap();
    s.advance(us(10));
    c.idle(&mut pmu, &s, 1).unwrap();
    pmu.pause(&s).unwrap();
    let accesses = s.records().len();
    s.advance(us(20));
    let a = c.poll(&mut pmu, s.now()).unwrap().unwrap();
    assert_eq!((a.delta.cycles, a.elapsed_us, a.idle), (20, 30, 1));
    c.idle(&mut pmu, &s, 2).unwrap();
    assert_eq!(c.latest().unwrap().idle, 2);
    s.advance(ms(10));
    assert_eq!(c.poll(&mut pmu, s.now()).unwrap().unwrap().delta.cycles, 0);
    assert_eq!(s.records().len(), accesses);
    s.with_device(|m, _| m.power_loss(m.config()));
    pmu.resume(&s).unwrap();
    c.wake(&mut pmu, &s, true).unwrap();
    assert_eq!(c.latest(), None);
    s.advance(us(8));
    assert_eq!(c.tick(&mut pmu, s.now()).unwrap().unwrap().delta.cycles, 16);
    assert_eq!(c.idle(&mut pmu, &s, 0), Err(Invalid::Depth.into()));
    c.idle(&mut pmu, &s, 1).unwrap();
    c.wake(&mut pmu, &s, false).unwrap();
    assert_eq!(c.latest().unwrap().idle, 0);
}
#[test]
fn timing() {
    let start = Instant::from_nanos(500);
    let mut cadence = Cadence::new(start, 800, 1000).unwrap();
    assert!(!cadence.admit(start + us(799)).unwrap());
    assert!(cadence.admit(start + us(800)).unwrap());
    assert!(!cadence.overdue(start + us(1800)).unwrap());
    assert!(cadence.overdue(start + us(1801)).unwrap());
    assert_eq!(cadence.admit(start), Err(Invalid::Timestamp.into()));
    assert!(Cadence::new(start, 10, 9).is_err());
    let s = world(0);
    let mut pmu = Pmu::new(Port(s.mmio()), Bank::CORE);
    pmu.start(&s).unwrap();
    let mut c = Controller::new(Config {
        ticks: 0,
        ..Config::periodic(Events::PMU)
    });
    assert_eq!(c.start(&mut pmu, &s), Err(Invalid::Config.into()));
    assert_eq!(pmu.used(), 0);
}
