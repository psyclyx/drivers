//! CPU QoS, hotplug, ACPM failures and thermal pressure arbitration.
use clock::{Ceiling, Demand, Manager, Provider};
use cpuidle::exynos::Pinned;
use ect::Ect;
use ect_model::{block, image, rates, words};
use gs_dvfs::{
    Error, Fault, Invalid, Map,
    cpu::{Change, Cluster, Clusters, Config, Policy, Services, State},
    opp::{Limits, Table},
};
use gs_dvfs_model::{Plugin, VOLTAGES, domain};
use hw::{NopHal, hal::block_on};
use proptest::prelude::*;
const C: Config = Config {
    cpus: 3,
    need_awake: true,
    require_tmu: true,
    resume: Some(1_000_000),
};
fn table() -> Table<'static> {
    Table::new(domain(0), Limits::OPEN).unwrap()
}
fn cpu() -> Cluster<'static> {
    Cluster::new(table(), C).unwrap()
}
fn run<F: core::future::Future>(f: F) -> F::Output {
    block_on(f, || panic!("unexpected yield"))
}
fn fixture() -> Vec<u8> {
    let d = rates(
        &[2_000_000, 1_500_000, 1_000_000, 500_000],
        Some(2),
        Some(3),
    );
    let params = words(&[6, 1, 0, 0, 500, 1500, 1000, 500]);
    image(&[
        ("DVFS", block(3, &[("core", d)])),
        ("GEN", block(1, &[("MINMAX_core", params)])),
    ])
}
#[test]
fn levels() {
    let data = fixture();
    let ect = Ect::new(&data).unwrap();
    let limits = Limits {
        max_uv: Some(900_000),
        ..Limits::OPEN
    };
    let t = Table::calibrated(domain(0), limits, ect, "core", 0).unwrap();
    assert_eq!((t.offset(), t.count()), (2, 2));
    assert_eq!(t.boot().khz, 1_000_000);
    assert_eq!(t.resume(None).khz, 500_000);
    assert_eq!(t.cpu(0), t.cooling(1));
    assert_eq!(t.cpu(1), t.cooling(0));
    assert_eq!(t.cpu(2), Err(Invalid::Level.into()));
    assert_eq!(t.cooling(2), Err(Invalid::Level.into()));
    assert_eq!(t.junction(0), t.highest());
    assert_eq!(t.junction(2), t.highest());
    assert_eq!(t.junction(3), t.lowest());
    assert_eq!(t.junction(u32::MAX), t.lowest());
    assert_eq!(t.up(501_000), t.highest());
    assert_eq!(t.down(999_999), t.lowest());
    assert_eq!(t.resolve(u32::MAX, u32::MAX, 750_000), t.lowest());
    let t = Table::new(domain(1), Limits::OPEN).unwrap();
    assert!(t.points().map(|p| p.khz).eq([750_000, 375_000]));
    assert_eq!(t.cpu(1).unwrap().khz, 750_000);
    let narrow = Table::new(
        domain(1),
        Limits {
            maximum: 700_000,
            ..Limits::OPEN
        },
    )
    .unwrap();
    assert_eq!(narrow.offset(), 1);
    assert_eq!(narrow.highest().khz, 375_000);
}
#[test]
fn mismatch() {
    let data = fixture();
    let ect = Ect::new(&data).unwrap();
    assert_eq!(
        Table::calibrated(domain(1), Limits::OPEN, ect, "core", 0).unwrap_err(),
        Invalid::Table.into()
    );
    assert_eq!(
        Table::calibrated(domain(0), Limits::OPEN, ect, "absent", 0).unwrap_err(),
        Fault::Calibration(ect::Error::Missing).into()
    );
    for (i, val) in [(12, 1_000_000), (16, 2_000_000), (15, 1_200_000)] {
        let mut words = VOLTAGES;
        words[i] = val;
        let d = Map::new(&words, 2).unwrap().domain(0).unwrap();
        assert_eq!(
            Table::new(
                d,
                Limits {
                    max_uv: Some(1_000_000),
                    ..Limits::OPEN
                }
            )
            .unwrap_err(),
            Invalid::Table.into()
        );
    }
    assert_eq!(
        Table::new(
            domain(0),
            Limits {
                max_uv: Some(1),
                ..Limits::OPEN
            }
        )
        .unwrap_err(),
        Invalid::Frequency.into()
    );
}
#[test]
fn permissions() {
    let mut fw = Plugin::default();
    let mut held = Pinned(1);
    let mut s = Services {
        bus: &mut fw,
        idle: &mut held,
        monitored: 1,
    };
    let mut c = cpu();
    assert_eq!(run(c.start(&mut s, &NopHal)), Err(Invalid::Awake.into()));
    assert_eq!(s.bus.log, [] as [[u32; 4]; 0]);
    s.idle.0 = 3;
    s.bus.reject = Some(3);
    assert_eq!(run(c.start(&mut s, &NopHal)), Err(Fault::Status(3).into()));
    s.bus.running[0] = 0;
    assert_eq!(run(c.start(&mut s, &NopHal)), Ok(0));
    assert_eq!(c.status().unwrap().target, 1_000_000);
    assert_eq!(
        run(c.apply(&mut s, &NopHal, Change::Target(1))),
        Err(Invalid::Thermal.into())
    );
    assert!(!c.pending());
    s.monitored = 3;
    run(c.apply(&mut s, &NopHal, Change::Target(1))).unwrap();
    assert_eq!(s.bus.running[0], 1_000_000);
    s.idle.0 = 0;
    assert_eq!(
        run(c.apply(&mut s, &NopHal, Change::Target(2))),
        Err(Invalid::Awake.into())
    );
    c.stop(&NopHal).unwrap();
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn cycle() {
    let mut fw = Plugin::default();
    let mut held = Pinned(3);
    let mut s = Services {
        bus: &mut fw,
        idle: &mut held,
        monitored: 3,
    };
    let mut c = cpu();
    run(c.start(&mut s, &NopHal)).unwrap();
    for (cmd, rate, pressure, state) in [
        (Change::Target(2), 1_500_000, 1_500_000, State::Online),
        (
            Change::Policy(Policy {
                minimum: 600_000,
                maximum: 1_200_000,
            }),
            1_000_000,
            1_000_000,
            State::Online,
        ),
        (Change::Junction(Some(2)), 500_000, 500_000, State::Online),
        (
            Change::Policy(Policy::OPEN),
            500_000,
            500_000,
            State::Online,
        ),
        (Change::Suspend(true), 500_000, 500_000, State::Suspended),
        (
            Change::Junction(None),
            1_000_000,
            1_500_000,
            State::Suspended,
        ),
        (Change::Suspend(false), 1_500_000, 1_500_000, State::Online),
        (Change::Online(false), 500_000, 1_500_000, State::Offline),
        (Change::Online(true), 1_500_000, 1_500_000, State::Online),
    ] {
        let out = run(c.apply(&mut s, &NopHal, cmd)).unwrap();
        assert_eq!((out.rate, out.thermal, c.state()), (rate, pressure, state));
        assert_eq!(s.bus.running[0], rate);
        assert_eq!(out.target, 1_500_000);
        if state != State::Online {
            assert_eq!(
                run(c.apply(&mut s, &NopHal, Change::Target(0))),
                Err(Invalid::State.into())
            );
        }
    }
}
#[test]
fn restore() {
    let mut fw = Plugin::default();
    let mut held = Pinned(3);
    let mut s = Services {
        bus: &mut fw,
        idle: &mut held,
        monitored: 3,
    };
    let mut c = cpu();
    run(c.start(&mut s, &NopHal)).unwrap();
    let saved = c.status();
    s.bus.reject = Some(5);
    assert_eq!(
        run(c.apply(&mut s, &NopHal, Change::Target(2))),
        Err(Fault::Status(5).into())
    );
    assert!(c.pending());
    assert_eq!(c.status(), saved);
    assert_eq!(
        run(c.apply(&mut s, &NopHal, Change::Suspend(true))),
        Err(Invalid::State.into())
    );
    s.bus.gone = true;
    assert_eq!(run(c.restore(&mut s, &NopHal)), Err(Error::Gone));
    assert!(c.pending());
    s.bus.gone = false;
    run(c.restore(&mut s, &NopHal)).unwrap();
    assert!(!c.pending());
    assert_eq!(c.status(), saved);
    assert_eq!(s.bus.running[0], 1_000_000);
}
#[test]
fn ports() {
    let mut fw = Plugin::default();
    let mut held = Pinned(3);
    let mut s = Services {
        bus: &mut fw,
        idle: &mut held,
        monitored: 3,
    };
    let mut c = cpu();
    run(c.start(&mut s, &NopHal)).unwrap();
    assert!(Clusters::new(&mut [cpu(), cpu()]).is_err());
    let mut domains = [c];
    let mut clocks = Clusters::new(&mut domains).unwrap();
    let mut caps = Manager::<u8, 3, Ceiling>::new();
    let mut floors = Manager::<u8, 3>::new();
    run(floors
        .port(&mut clocks, 0)
        .request(&mut s, &NopHal, 0, Demand::from_khz(1_200_000)))
    .unwrap();
    assert_eq!(s.bus.running[0], 1_500_000);
    run(caps
        .port(&mut clocks, 1)
        .request(&mut s, &NopHal, 0, Ceiling::Rate(990_000_000)))
    .unwrap();
    assert_eq!(s.bus.running[0], 500_000);
    s.bus.reject = Some(7);
    assert!(
        run(caps
            .port(&mut clocks, 1)
            .request(&mut s, &NopHal, 0, Ceiling::Unbounded))
        .is_err()
    );
    assert_eq!(caps.pending(), Some(0));
    run(caps.recover(&mut clocks, &mut s, &NopHal)).unwrap();
    assert_eq!(s.bus.running[0], 500_000);
    run(caps
        .port(&mut clocks, 1)
        .request(&mut s, &NopHal, 0, Ceiling::Unbounded))
    .unwrap();
    assert_eq!(s.bus.running[0], 1_500_000);
    run(floors
        .port(&mut clocks, 0)
        .request(&mut s, &NopHal, 0, Demand::Off))
    .unwrap();
    assert_eq!(s.bus.running[0], 1_000_000);
}
#[test]
fn send() {
    gs_acpm_model::with_queue::<4>(|mut fw| {
        let mut held = Pinned(3);
        let mut s = Services {
            bus: &mut fw,
            idle: &mut held,
            monitored: 3,
        };
        let mut c = cpu();
        {
            let f = c.start(&mut s, &NopHal);
            hw::testing::assert_send(&f);
            println!("cpu_start {}", size_of_val(&f));
        }
        {
            let f = c.apply(&mut s, &NopHal, Change::Target(2));
            hw::testing::assert_send(&f);
            println!("cpu_change {}", size_of_val(&f));
        }
        {
            let f = c.restore(&mut s, &NopHal);
            hw::testing::assert_send(&f);
            println!("cpu_restore {}", size_of_val(&f));
        }
    });
}
proptest! {
    #[test]
    fn rounding(request in 0..=1_750_000u32, low in 0..=1_750_000u32, high in 0..=1_750_000u32, maximum in 750_000..=1_600_000u32){
        let t=Table::new(domain(0),Limits{maximum,..Limits::OPEN}).unwrap();
        let mut list=vec![500_000,1_000_000,1_500_000];
        list.retain(|&f|f<=maximum);
        let max=list.iter().copied().filter(|&f|f<=high).max().unwrap_or(500_000);
        let expected=list.iter().copied().find(|&f|f>=low.max(request)).unwrap_or(max).min(max);
        prop_assert_eq!(t.resolve(request,low,high).khz,expected);
        prop_assert_eq!(t.count() as usize,list.len());
    }
}

#[test]
fn combined() {
    use gs_dvfs::{
        Controller,
        clocks::{Clocks, Output},
        cpu::Combined,
    };
    let mut fw = Plugin::default();
    let mut held = Pinned(3);
    let mut service = Services {
        bus: &mut fw,
        idle: &mut held,
        monitored: 3,
    };
    let mut c = cpu();
    run(c.start(&mut service, &NopHal)).unwrap();
    let mut other = Controller::new(domain(1), false);
    run(other.start(service.bus, &NopHal)).unwrap();
    assert!(Output::calibrated(&mut other, &table()).is_err());
    let mut outputs =
        [Output::calibrated(&mut other, &Table::new(domain(1), Limits::OPEN).unwrap()).unwrap()];
    let mut clocks = Clocks::new(&mut outputs).unwrap();
    let mut list = [c];
    let mut clusters = Clusters::new(&mut list).unwrap();
    let mut group = Combined {
        cpus: &mut clusters,
        devices: &mut clocks,
    };
    let mut cap = Manager::<u8, 2, Ceiling>::new();
    run(group.request(&mut service, &NopHal, 1, Demand::from_khz(750_000))).unwrap();
    for (id, limit) in [(0, 500_000), (1, 375_000)] {
        run(cap
            .port(&mut group, 0)
            .request(&mut service, &NopHal, id, Ceiling::from_khz(limit)))
        .unwrap();
    }
    assert_eq!(service.bus.running, [500_000, 375_000]);
    for id in [1, 0] {
        run(cap
            .port(&mut group, 0)
            .request(&mut service, &NopHal, id, Ceiling::Unbounded))
        .unwrap();
    }
    assert_eq!(service.bus.running, [1_000_000, 750_000]);
}
