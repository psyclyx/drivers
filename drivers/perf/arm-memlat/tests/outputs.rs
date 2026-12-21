//! Clock, firmware and RPM client integration and partial vote recovery.
mod common;
use arm_memlat::{
    Cache, Error, Fault, Invalid, Point, Rule, Secondary, Table, Unit, Votes, bandwidth,
};
use arm_memlat_model::Sink;
use clock::{Demand, Manager};
use common::{curve, interval, policy, traffic, world};
use hw::{
    Kind, Mmio, NopHal,
    time::{ms, us},
};
use interconnect::{Bandwidth, OperatingPoints};
use sim::{DMA_BASE, Sim};
#[test]
fn l3() {
    use qcom_epss::{L3, Target};
    use qcom_epss_model::{INPUTS, Model};
    let s = Sim::new(Model::default(), DMA_BASE);
    let mut cpu = L3::new(s.mmio(), INPUTS);
    cpu.start(&s).unwrap();
    let table = Table::new(
        Rule::CeilingMhz,
        &[
            Point {
                khz: 800_000,
                target: 768_000_000,
            },
            Point {
                khz: 1_600_000,
                target: 1_536_000_000,
            },
        ],
    )
    .unwrap();
    let p = policy(false, Cache::L2, table);
    let target = Target::Cpu(6);
    let mut votes = Votes::single(target, Unit::Hertz);
    for (rate, slot) in [
        (700_000_000, 1),
        (800_999_000, 1),
        (801_000_000, 2),
        (1_700_000_000, 2),
    ] {
        let a = interval(false, rate, traffic());
        let decision = p.evaluate(a).unwrap();
        s.run(votes.apply(&mut cpu, &mut (), &s, decision.target))
            .unwrap();
        assert_eq!(s.mmio().read(target.register().unwrap()), slot);
    }
    s.run(votes.apply(&mut cpu, &mut (), &s, 0)).unwrap();
    cpu.stop(&s).unwrap();
    assert_eq!(s.mmio().read(target.register().unwrap()), 0);
}
#[test]
fn ddr() {
    use qcom_icc::{
        Config, Controller, Path,
        holi::{MASTER_AMPSS_M0, SLAVE_EBI},
    };
    use qcom_icc_model::{Clocks, Model as FabricModel, Service};
    let s = world(0);
    let memory = Sim::new(FabricModel::default(), DMA_BASE);
    let system = Sim::new(FabricModel::default(), DMA_BASE);
    let mut icc = Controller::<_, _, 1>::new(memory.mmio(), system.mmio(), Config::HOLI).unwrap();
    let mut clocks = Clocks::default();
    let mut service = Service::default();
    let path = Path::new(MASTER_AMPSS_M0, SLAVE_EBI).unwrap();
    let table = Table::new(
        Rule::CeilingMhz,
        &[Point {
            khz: 850_000,
            target: 1200,
        }],
    )
    .unwrap();
    let p = policy(false, Cache::L3, table);
    let t = p
        .evaluate(interval(false, 700_000_000, traffic()))
        .unwrap()
        .target;
    let opp = OperatingPoints::new(&[128, 512, 2048]).unwrap();
    s.run_within(ms(20), async {
        icc.start(&mut service, &mut clocks, &s).await.unwrap();
        icc.sync(&mut service, &mut clocks, &s).await.unwrap();
        for (target, peak) in [
            (Some(t), Some(2_147_483_000)),
            (Some(0), Some(134_217_000)),
            (None, None),
        ] {
            let mut port = icc.port(&mut clocks, 0, path, true).unwrap();
            bandwidth(&mut port, &mut service, &s, opp, target)
                .await
                .unwrap();
            assert_eq!(
                icc.clients()[0].map(|v| v.bandwidth),
                peak.map(|peak| Bandwidth { average: 0, peak })
            );
        }
        icc.stop(&mut service, &mut clocks, &s).await.unwrap();
    })
    .unwrap();
}
#[test]
fn dsu_and_secondary() {
    use gs_dvfs::{
        Controller,
        clocks::{Clocks, Output},
    };
    use gs_dvfs_model::{Plugin, domain};
    let mut plugin = Plugin::default();
    let mut primary = Controller::new(domain(0), true);
    let mut bus = Controller::new(domain(1), false);
    let s = world(0);
    s.run(primary.start(&mut plugin, &s)).unwrap();
    s.run(bus.start(&mut plugin, &s)).unwrap();
    let mut outputs = [
        Output::new(&mut primary, 0, 1_500_000).unwrap(),
        Output::new(&mut bus, 0, 750_000).unwrap(),
    ];
    let mut clocks = Clocks::new(&mut outputs).unwrap();
    let follow = Table::new(
        Rule::FloorKhz,
        &[
            Point {
                khz: 500_000,
                target: 375_000,
            },
            Point {
                khz: 1_000_000,
                target: 750_000,
            },
        ],
    )
    .unwrap();
    let links = [Secondary {
        id: 1,
        table: follow,
    }];
    let mut votes = Votes::linked(0, &links).unwrap();
    let mut consumers = Manager::<_, 2>::new();
    let p = policy(true, Cache::L2, curve(Rule::FloorKhz));
    for (hz, expected) in [
        (1_400_000_000, [1_500_000, 750_000]),
        (900_000_000, [1_000_000, 750_000]),
        (800_000_000, [500_000, 375_000]),
    ] {
        let target = p.evaluate(interval(true, hz, traffic())).unwrap().target;
        s.run(votes.apply(
            &mut consumers.port(&mut clocks, 42),
            &mut plugin,
            &s,
            target,
        ))
        .unwrap();
        assert_eq!(&plugin.running[..2], &expected);
    }
    s.run(votes.apply(&mut consumers.port(&mut clocks, 42), &mut plugin, &s, 0))
        .unwrap();
    for id in 0..=1 {
        assert_eq!(consumers.demand(id), Demand::Off);
    }
}
#[test]
fn provider_errors() {
    let s = world(0);
    let mut raw = clock_model::Model::<u16>::default();
    let mut consumers = Manager::<_, 2>::new();
    let links = [Secondary {
        id: 4,
        table: curve(Rule::FloorKhz),
    }];
    let mut votes = Votes::linked(3, &links).unwrap();
    assert!(Votes::linked(4, &links).is_err());
    raw.fail = Some((1, Kind::Device));
    let r = s.run(votes.apply(&mut consumers.port(&mut raw, 1), &mut (), &s, 1_000_000));
    assert_eq!(r, Err(Fault::Clock(Kind::Device).into()));
    assert_eq!(votes.pending(), Some(1_000_000));
    assert_eq!(votes.current(), 0);
    assert_eq!(
        s.run(votes.apply(&mut consumers.port(&mut raw, 1), &mut (), &s, 0)),
        Err(Invalid::Pending.into())
    );
    assert_eq!(consumers.pending(), Some(3));
    s.run(consumers.recover(&mut raw, &mut (), &s)).unwrap();
    s.run(votes.recover(&mut consumers.port(&mut raw, 1), &mut (), &s))
        .unwrap();
    assert_eq!(
        raw.attempts,
        [
            (4, Demand::Rate(1_000_000_000)),
            (3, Demand::Rate(1_000_000_000)),
            (3, Demand::Off),
            (4, Demand::Off)
        ]
    );
    assert_eq!(votes.pending(), None);
    let mut sink = Sink {
        reject: Some(Kind::Gone),
        ..Sink::default()
    };
    assert_eq!(
        s.run(bandwidth(
            &mut sink,
            &mut (),
            &s,
            OperatingPoints::DIRECT,
            None
        )),
        Err(Error::Gone)
    );
}
#[test]
fn cancellation() {
    let s = world(0);
    let mut raw = clock_model::Model::<u8>::default();
    let links = [Secondary {
        id: 1,
        table: curve(Rule::FloorKhz),
    }];
    let mut votes = Votes::linked(0, &links).unwrap();
    s.run(votes.apply(&mut raw, &mut (), &s, 1_500_000))
        .unwrap();
    raw.delay = us(10);
    let r = s.run_within(us(15), votes.apply(&mut raw, &mut (), &s, 0));
    assert_eq!(r, None);
    assert_eq!(votes.pending(), Some(0));
    s.run(votes.recover(&mut raw, &mut (), &s)).unwrap();
    assert_eq!(votes.current(), 1_500_000);
    assert_eq!(votes.pending(), None);
    let raised = Demand::Rate(1_500_000_000);
    assert_eq!(
        raw.attempts,
        [
            (1, raised),
            (0, raised),
            (0, Demand::Off),
            (1, Demand::Off),
            (1, raised),
            (0, raised)
        ]
    );
}
#[test]
fn send() {
    let mut clocks = clock_model::Model::<u16>::default();
    let mut v = Votes::single(1, Unit::Kilohertz);
    let mut path = Sink::default();
    let mut b = ();
    {
        let f = v.apply(&mut clocks, &mut b, &NopHal, 1000);
        hw::testing::assert_send(&f);
        println!("apply {}", size_of_val(&f));
    }
    {
        let f = v.recover(&mut clocks, &mut b, &NopHal);
        hw::testing::assert_send(&f);
        println!("recover {}", size_of_val(&f));
    }
    {
        let f = bandwidth(
            &mut path,
            &mut b,
            &NopHal,
            OperatingPoints::DIRECT,
            Some(10),
        );
        hw::testing::assert_send(&f);
        println!("bandwidth {}", size_of_val(&f));
    }
}
