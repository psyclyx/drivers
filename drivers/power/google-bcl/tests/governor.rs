//! Overlapping alerts and interruptible reconciliation, including the
//! PMIC child and ACPM clock endpoint on the same worker.
use clock::{
    Ceiling::{self, Rate, Unbounded},
    Demand, Provider,
};
use clock_model::Model;
use google_bcl::{
    Config, Error, Governor, Invalid, Severity, Timeouts, Warnings, Zone,
    warning::{Meter, ZONES, smpl_mv},
};
use hw::{Kind, NopHal, time::ms};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
fn config() -> Config<u8, 2> {
    let mut cfg = Config::new([0, 1], Timeouts::LINUX);
    cfg.warnings[Zone::Oilo1.index()] = [Rate(500_000_000), Unbounded];
    cfg.warnings[Zone::Uvlo1.index()] = [Unbounded, Rate(375_000_000)];
    cfg.warnings[Zone::Uvlo2.index()] = [Rate(1_000_000_000), Rate(375_000_000)];
    cfg
}
fn sim() -> Sim<FlatRegs> {
    Sim::new(FlatRegs::new(0), DMA_BASE)
}
#[test]
fn overcurrent_deadline() {
    let mut cfg = config();
    cfg.timing.overload = Some(ms(12));
    cfg.timing.hold = ms(7);
    let mut g = Governor::new(&cfg).unwrap();
    let s = sim();
    let z = Zone::Oilo1;
    g.assert(s.now(), z.mask()).unwrap();
    let start = s.now();
    assert_eq!(g.severity(start, z), Some(Severity::Light));
    assert_eq!(g.next(), Some(start + ms(5)));
    s.advance(ms(5));
    assert_eq!(g.due(s.now()), z.mask());
    g.sample(s.now(), z.mask(), Warnings::NONE).unwrap();
    assert_eq!(g.next(), Some(start + ms(7)));
    assert_eq!(g.severity(s.now(), z), Some(Severity::Medium));
    s.advance(ms(5));
    g.assert(s.now(), z.mask()).unwrap();
    g.sample(s.now(), Zone::Uvlo2.mask(), Warnings::NONE)
        .unwrap();
    assert_eq!(g.severity(s.now(), z), Some(Severity::Heavy));
    assert_eq!(g.overload_deadline(), Some(start + ms(12)));
    assert!(!g.alarm());
    s.advance(ms(2));
    g.advance(s.now());
    assert!(g.alarm());
    assert_eq!(g.acknowledge(), Err(Error::Invalid(Invalid::State)));
    g.sample(s.now(), z.mask(), Warnings::NONE).unwrap();
    assert!(g.alarm());
    g.acknowledge().unwrap();
    assert!(!g.alarm());
    assert_eq!(g.next(), None);
}
#[test]
fn ramp() {
    let s = sim();
    let mut cfg = config();
    let stages = [
        [Rate(600), Rate(200)],
        [Rate(800), Rate(300)],
        [Rate(900), Unbounded],
    ];
    cfg.ramp = Some(stages);
    let mut g = Governor::new(&cfg).unwrap();
    let mut p = Model::default();
    g.assert(s.now(), Zone::Oilo1.mask().union(Zone::Uvlo1.mask()))
        .unwrap();
    s.run(g.sync(&mut p, &mut (), &s)).unwrap();
    assert_eq!(
        s.run(g.stop(&mut p, &mut (), &s)),
        Err(Error::Invalid(Invalid::State))
    );
    g.sample(s.now(), Zone::Oilo1.mask(), Warnings::NONE)
        .unwrap();
    assert_eq!(g.ramp(), None);
    assert_eq!(g.active(), Zone::Uvlo1.mask());
    g.sample(s.now(), Warnings::ALL, Warnings::NONE).unwrap();
    for (i, limits) in stages.into_iter().enumerate() {
        s.advance(ms(80));
        g.advance(s.now());
        assert_eq!(g.ramp(), Some(i));
        assert!(g.pending());
        assert_eq!(g.desired(), limits);
        s.run(g.sync(&mut p, &mut (), &s)).unwrap();
        assert!(!g.pending());
        assert_eq!(g.next(), Some(s.now() + ms(30)));
        s.advance(ms(30));
        g.advance(s.now());
    }
    assert_eq!(g.ramp(), None);
    assert_eq!(g.desired(), [Unbounded; 2]);
    s.run(g.stop(&mut p, &mut (), &s)).unwrap();
    assert!(!g.pending());
    assert!(g.assert(s.now(), Warnings::ALL).is_err());
}
#[test]
fn cancellation() {
    let s = sim();
    let cfg = config();
    let mut g = Governor::new(&cfg).unwrap();
    let mut clock = Model {
        delay: ms(3),
        ..Model::default()
    };
    g.assert(s.now(), Zone::Uvlo2.mask()).unwrap();
    assert!(
        s.run_within(ms(4), g.sync(&mut clock, &mut (), &s))
            .is_none()
    );
    assert!(g.pending());
    assert_eq!(clock.attempts.len(), 2);
    g.sample(s.now(), Warnings::ALL, Warnings::NONE).unwrap();
    clock.fail = Some((2, Kind::Gone));
    assert_eq!(s.run(g.sync(&mut clock, &mut (), &s)), Err(Error::Gone));
    assert!(g.pending());
    s.run(g.stop(&mut clock, &mut (), &s)).unwrap();
    assert_eq!(&clock.attempts[3..], &[(0, Unbounded), (1, Unbounded)]);
}
#[test]
fn tighten_before_relax() {
    let s = sim();
    let cfg = config();
    let mut g = Governor::new(&cfg).unwrap();
    let mut p = Model::default();
    g.assert(s.now(), Zone::Oilo1.mask()).unwrap();
    s.run(g.sync(&mut p, &mut (), &s)).unwrap();
    g.sample(s.now(), Warnings::ALL, Zone::Uvlo1.mask())
        .unwrap();
    s.run(g.sync(&mut p, &mut (), &s)).unwrap();
    assert_eq!(
        p.attempts,
        [
            (0, Rate(500_000_000)),
            (1, Rate(375_000_000)),
            (0, Unbounded)
        ]
    );
}
#[test]
fn pmic_to_acpm() {
    use gs_dvfs::clocks::{Clocks, Output};
    use gs_dvfs_model::{Plugin, domain};
    use max77779::{Controller, Source, droop::Cause};
    use max77779_model::{ByteBank, ModelConfig, PMIC};
    let s = sim();
    let mut i2c = i2c_model::SimI2c::new(ModelConfig::default().bus());
    let mut main = Controller::new(PMIC);
    let mut plugin = Plugin::default();
    let mut first = gs_dvfs::Controller::new(domain(0), false);
    let mut second = gs_dvfs::Controller::new(domain(1), false);
    s.run(first.start(&mut plugin, &s)).unwrap();
    s.run(second.start(&mut plugin, &s)).unwrap();
    let mut out = [
        Output::new(&mut first, 0, u32::MAX).unwrap(),
        Output::new(&mut second, 0, u32::MAX).unwrap(),
    ];
    let mut clocks = Clocks::new(&mut out).unwrap();
    let mut caps = clock::Manager::<_, 4, Ceiling>::new();
    for (id, hz) in [(0, 1_500_000_000), (1, 750_000_000)] {
        s.run(clocks.request(&mut plugin, &s, id, Demand::Rate(hz)))
            .unwrap();
    }
    let cfg = config();
    let mut g = Governor::new(&cfg).unwrap();
    s.run(main.start(&mut i2c, &s)).unwrap();
    s.run(main.unmask(&mut i2c, &s, Source::Droop.bit()))
        .unwrap();
    s.run(main.droop_unmask(&mut i2c, &s, 0xf0)).unwrap();
    i2c.bus
        .target_mut::<ByteBank>(PMIC.addr)
        .unwrap()
        .device
        .droop([true, false, false, true]);
    assert!(i2c.bus.irq_asserted(PMIC.addr));
    let batch = s.run(main.take_droop(&mut i2c, &s)).unwrap();
    let pending = batch.comparators();
    assert_eq!(batch.pending, 0);
    let raised = Warnings::NONE
        .with(Zone::Uvlo2, pending & Cause::Uvlo2.bit() != 0)
        .with(Zone::Oilo1, pending & Cause::Oilo1.bit() != 0);
    g.assert(s.now(), raised).unwrap();
    s.run(main.ack(&mut i2c, &s, Source::Droop.bit())).unwrap();
    assert!(!i2c.bus.irq_asserted(PMIC.addr));
    plugin.reject = Some(1);
    assert!(
        s.run(g.sync(&mut caps.port(&mut clocks, 1), &mut plugin, &s))
            .is_err()
    );
    s.run(caps.recover(&mut clocks, &mut plugin, &s)).unwrap();
    s.run(g.sync(&mut caps.port(&mut clocks, 1), &mut plugin, &s))
        .unwrap();
    assert_eq!(plugin.running, [500_000, 375_000]);
    let low = s.now();
    s.advance(ms(1));
    i2c.bus
        .target_mut::<ByteBank>(PMIC.addr)
        .unwrap()
        .device
        .droop([true, false, false, false]);
    let next = s.run(main.take_droop(&mut i2c, &s)).unwrap();
    assert_eq!(next.comparators(), Cause::Oilo1.bit());
    g.assert(s.now(), Zone::Oilo1.mask()).unwrap();
    s.run(main.ack(&mut i2c, &s, Source::Droop.bit())).unwrap();
    g.sample(low, Zone::Oilo1.mask(), Warnings::NONE).unwrap();
    assert_eq!(g.active(), raised);
    assert!(!g.pending());
    g.sample(s.now(), Zone::Oilo1.mask(), Warnings::NONE)
        .unwrap();
    s.run(g.sync(&mut caps.port(&mut clocks, 1), &mut plugin, &s))
        .unwrap();
    assert_eq!(plugin.running, [1_000_000, 375_000]);
    g.sample(s.now(), Zone::Uvlo2.mask(), Warnings::NONE)
        .unwrap();
    s.run(g.stop(&mut caps.port(&mut clocks, 1), &mut plugin, &s))
        .unwrap();
    assert_eq!(plugin.running, [1_500_000, 750_000]);
}

#[test]
fn invalid() {
    let mut cfg = config();
    cfg.clocks[0] = 1;
    assert!(matches!(
        Governor::new(&cfg),
        Err(Error::Invalid(Invalid::Domain))
    ));
    cfg.clocks[0] = 0;
    cfg.ramp = Some([[Rate(3); 2], [Rate(2); 2], [Rate(5); 2]]);
    assert!(matches!(
        Governor::new(&cfg),
        Err(Error::Invalid(Invalid::Rate))
    ));
    cfg.ramp = None;
    cfg.timing.ramp = ms(0);
    assert!(matches!(
        Governor::new(&cfg),
        Err(Error::Invalid(Invalid::Timeouts))
    ));
    let mut m = Meter::new(0xfff, [1; 12]).unwrap();
    m.assert(0x8234);
    assert_eq!(m.active(), 0x234);
    assert!(m.sample(&[u32::MAX; 12]).is_err());
    assert_eq!(m.active(), 0x234);
}
#[test]
fn send() {
    let cfg = config();
    let mut g = Governor::new(&cfg).unwrap();
    let mut c = Model::default();
    let mut bus = ();
    {
        let f = g.sync(&mut c, &mut bus, &NopHal);
        hw::testing::assert_send(&f);
        println!("sync {}", size_of_val(&f));
    }
    let f = g.stop(&mut c, &mut bus, &NopHal);
    hw::testing::assert_send(&f);
    println!("stop {}", size_of_val(&f));
}
proptest! {
    #[test]
    fn stale_level(repeat in 1u64..=u64::MAX, sample in any::<u64>(), irq in any::<bool>()) {
        use hw::Instant;
        let mut cfg = config();
        cfg.timing.overload = Some(ms(10));
        let mut g = Governor::new(&cfg).unwrap();
        let oil = Zone::Oilo1.mask();
        g.assert(Instant::ZERO, oil.union(Zone::Uvlo1.mask())).unwrap();
        let high = Instant::from_nanos(repeat);
        if irq { g.assert(high, oil).unwrap(); } else { g.sample(high, oil, oil).unwrap(); }
        prop_assert_eq!(g.overload_deadline(), Some(Instant::ZERO + ms(10)));
        // Even a second, older edge cannot roll back the observation.
        g.assert(Instant::ZERO, oil).unwrap();
        g.sample(Instant::from_nanos(sample), Warnings::ALL, Warnings::NONE).unwrap();
        prop_assert_eq!(g.active(), if sample < repeat { oil } else { Warnings::NONE });
        prop_assert_eq!(g.alarm(), sample.max(repeat) >= 10_000_000);
    }

    #[test]
    fn meters(m in 0u16..=4095,t in any::<[u8;12]>(),raw in any::<[u16;12]>()){
        let expected=raw.iter().enumerate().fold(0,|a,(i,v)|if *v >= (u16::from(t[i])+1)*16 {a|(1<<i)}else{a});
        let mut meter=Meter::new(m,t).unwrap();
        prop_assert_eq!(meter.sample(&raw.map(u32::from)),Ok(m&expected));
    }
    #[test]
    fn flags(bits in 0u32..=0x1ffff,code in any::<u8>()){
        let f=Warnings::new(bits).unwrap();
        let mask=f.iter().fold(0,|a,z|a|z.mask().bits());
        prop_assert_eq!(mask,bits);
        for (i,z) in ZONES.into_iter().enumerate(){prop_assert_eq!(f.contains(z),bits&(1<<i)!=0);}
        prop_assert_eq!(smpl_mv(code),(code<8).then_some(2600+100*u16::from(code)));
        prop_assert_eq!(Zone::SoftCpu1.ocp_ma(code),(code<32).then(||8000-166*u16::from(code)));
    }
}
