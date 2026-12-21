//! Kernel-side adjustment, alarms and PMIC handoff.
use hw::{
    Instant,
    time::{ms, s},
};
use proptest::prelude::*;
use qcom_qg::{
    Controller, Invalid, Sample, Storage,
    charge::Charge,
    soc::{Config, Context, Estimate, Health, Hold, Power, Status, Taper, Tracker, Voltage},
    wire,
};
use qcom_qg_model::{CONFIG, Fault, Gauge, PAGE, RECORD, SDAM, Store, bus};
const USB: Power = Power {
    connected: true,
    status: Status::Charging,
    ..Power::UNPLUGGED
};
fn event(seconds: u64, power: Power) -> Context {
    Context {
        now: Instant::ZERO + s(seconds),
        power,
        temperature_mc: Some(23_000),
        fifo_left: s(64),
    }
}
fn estimate(system_bp: u16) -> Estimate {
    Estimate {
        system_bp,
        battery_bp: Some(system_bp),
        sample: Sample {
            voltage_uv: 4_000_000,
            current_ua: -3_000_000,
        },
        average_uv: None,
    }
}
fn taper() -> Config {
    Config {
        taper: Some(Taper {
            entry_bp: 9000,
            termination_ua: 300_000,
        }),
        ..Config::new(3_200_000)
    }
}
fn low() -> Config {
    Config {
        voltage: Some(Voltage {
            entry_uv: 3_400_000,
            blend: false,
        }),
        ..Config::new(3_200_000)
    }
}
fn hold() -> Config {
    Config {
        hold: Some(Hold {
            recharge: 97,
            linearize: true,
            request_recharge: true,
        }),
        ..Config::new(3_200_000)
    }
}

#[test]
fn taper_limits_slew_and_widens_the_interpolation() {
    let mut tracker = Tracker::new(taper(), 90).unwrap();
    let mut e = estimate(9000);
    for i in 0..2 {
        assert_eq!(tracker.observe(event(i, USB), e).unwrap().target, 90);
    }
    e.sample.current_ua = -300_000;
    // The change in current times 1000 exceeds i32::MAX at the end.
    for (i, percent) in [
        90, 90, 91, 91, 92, 93, 93, 94, 95, 95, 96, 96, 97, 97, 98, 98, 99, 99, 99, 99, 99, 100,
    ]
    .into_iter()
    .enumerate()
    {
        let report = tracker.observe(event(2 + i as u64, USB), e).unwrap();
        assert_eq!(report.target, percent);
        assert_eq!(report.monotonic, percent);
    }
    e.sample.current_ua = -1_000_000;
    assert_eq!(
        tracker
            .observe(
                event(
                    30,
                    Power {
                        limited: true,
                        ..USB
                    }
                ),
                e
            )
            .unwrap()
            .target,
        100
    );
    assert_eq!(tracker.observe(event(31, USB), e).unwrap().target, 90);
    assert_eq!(
        tracker
            .observe(
                event(
                    32,
                    Power {
                        health: Health::Derated,
                        ..USB
                    }
                ),
                e
            )
            .unwrap()
            .target,
        90
    );
}

#[test]
fn final_voltage_rebases_and_empty_has_hysteresis() {
    let mut t = Tracker::new(low(), 20).unwrap();
    let mut e = estimate(2000);
    e.sample.current_ua = 200_000;
    for (j, (uv, target)) in [
        (3_400_000, 20),
        (3_300_000, 10),
        (3_250_000, 5),
        (3_200_000, 0),
        (3_450_000, 20),
        (3_300_000, 20),
        (3_350_000, 20),
        (3_275_000, 10),
    ]
    .into_iter()
    .enumerate()
    {
        e.sample.voltage_uv = uv;
        let r = t.observe(event(j as u64, Power::UNPLUGGED), e).unwrap();
        assert_eq!(r.target, target);
        if j == 1 {
            assert_eq!(r.next, Some(Instant::ZERO + s(11)));
        }
    }
    e.average_uv = Some(3_250_000);
    e.sample.voltage_uv = 3_199_999;
    assert_eq!(t.observe(event(9, Power::UNPLUGGED), e).unwrap().target, 1);
    e.average_uv = Some(3_249_999);
    assert_eq!(t.observe(event(10, Power::UNPLUGGED), e).unwrap().target, 0);
    assert_eq!(t.observe(event(11, USB), e).unwrap().target, 20);
}

#[test]
fn blended_weight_and_discharge_correction_do_not_stack() {
    let mut cfg = low();
    cfg.discharge = true;
    cfg.voltage.as_mut().unwrap().blend = true;
    let mut t = Tracker::new(cfg, 15).unwrap();
    let mut e = estimate(2000);
    e.sample.current_ua = 200_000;
    let unplugged = event(0, Power::UNPLUGGED);
    for (raw, displayed) in [(4500, 15), (4401, 15), (4400, 14), (4300, 14)] {
        e.battery_bp = Some(raw);
        assert_eq!(t.observe(unplugged, e).unwrap().monotonic, displayed);
    }
    e.sample.voltage_uv = 3_400_000;
    e.battery_bp = Some(4200);
    assert_eq!(t.observe(unplugged, e).unwrap().target, 20);
    e.sample.voltage_uv = 3_250_000;
    e.system_bp = 1000;
    // Half system weighting. Voltage interpolation gives 5%.
    assert_eq!(t.observe(unplugged, e).unwrap().target, 7);
}

#[test]
fn scale_only_when_permitted_and_due() {
    let mut t = Tracker::new(Config::new(3_200_000), 50).unwrap();
    let offline = event(0, Power::UNPLUGGED);
    let a = t.observe(offline, estimate(5350)).unwrap();
    assert_eq!((a.target, a.monotonic, a.next), (54, 50, None));
    let blocked = Power {
        status: Status::Idle,
        ..USB
    };
    assert_eq!(t.poll(event(5, blocked)).unwrap(), a);
    for (time, monotonic, next) in [
        (8, 51, Some(28)),
        (27, 51, Some(28)),
        (28, 52, Some(48)),
        (60, 53, Some(80)),
        (80, 54, None),
    ] {
        let a = t.poll(event(time, USB)).unwrap();
        assert_eq!(
            (a.monotonic, a.next),
            (monotonic, next.map(|t| Instant::ZERO + s(t)))
        );
    }
    let mut cold = event(90, USB);
    cold.temperature_mc = Some(-1);
    cold.fifo_left = ms(2000);
    let a = t.observe(cold, estimate(6000)).unwrap();
    assert_eq!(a.next, Some(cold.now + s(4)));
    assert_eq!(t.poll(event(80, USB)), Err(Invalid::State.into()));
    assert_eq!(t.poll(cold), Ok(a));
    assert_eq!(
        t.poll(event(94, Power::UNPLUGGED)).unwrap().monotonic,
        a.monotonic
    );
    assert_eq!(
        t.observe(event(95, USB), estimate(5700)).unwrap().next,
        Some(Instant::ZERO + s(125))
    );
}

#[test]
fn full_latch_recharge_hint_and_linearized_unplug() {
    let mut t = Tracker::new(hold(), 99).unwrap();
    let done = Power {
        status: Status::Full,
        done: true,
        ..USB
    };
    assert_eq!(
        t.poll(event(
            0,
            Power {
                health: Health::Derated,
                ..done
            }
        ))
        .unwrap()
        .percent,
        99
    );
    assert_eq!(t.poll(event(1, done)).unwrap().percent, 100);
    for (time, level, recharge) in [(2, 98, false), (3, 97, true), (4, 96, true)] {
        let r = t.observe(event(time, done), estimate(9600)).unwrap();
        assert_eq!((r.monotonic, r.percent, r.recharge), (level, 100, recharge));
    }
    for (time, percent) in [
        (5, 100),
        (124, 100),
        (125, 99),
        (245, 98),
        (365, 97),
        (485, 96),
    ] {
        let r = t.poll(event(time, Power::UNPLUGGED)).unwrap();
        assert!(!r.recharge);
        assert_eq!(r.percent, percent);
        assert_eq!(r.next.is_none(), time == 485);
    }
}
#[test]
fn endpoints_and_rejections() {
    let mut cfg = Config {
        step: 4,
        ..Config::new(3_200_000)
    };
    let mut t = Tracker::new(cfg, 98).unwrap();
    let c = event(1, USB);
    assert_eq!(t.observe(c, estimate(9999)).unwrap().monotonic, 98);
    assert_eq!(t.observe(c, estimate(10_000)).unwrap().monotonic, 100);
    assert_eq!(t.observe(c, estimate(9900)).unwrap().target, 100);
    assert_eq!(t.observe(c, estimate(9899)).unwrap().target, 99);
    assert_eq!(t.observe(c, estimate(9900)).unwrap().target, 99);
    assert_eq!(t.observe(c, estimate(10_001)), Err(Invalid::Soc.into()));
    cfg.step = 0;
    assert!(Tracker::new(cfg, 98).is_err());
    assert!(Tracker::new(low(), 101).is_err());
    cfg = low();
    cfg.cutoff_uv = 3_400_000;
    assert!(Tracker::new(cfg, 20).is_err());
    cfg = taper();
    cfg.taper.as_mut().unwrap().termination_ua = 0;
    assert!(Tracker::new(cfg, 20).is_err());
}

#[test]
fn fifo_to_register_and_retention_can_retry_a_failed_write() {
    let h = sim::Sim::new(sim::FlatRegs::new(0), sim::DMA_BASE);
    let mut b = bus();
    let mut c = Controller::new(CONFIG);
    h.run(c.start(&mut b, &h)).unwrap();
    let mut soc = Tracker::new(taper(), 90).unwrap();
    let mut counter = Charge::new(4_000_000, 9250).unwrap();
    let batch = h.run(c.snapshot(&mut b, &h)).unwrap();
    counter.apply(&batch);
    let estimate = Estimate {
        system_bp: counter.soc(),
        battery_bp: Some(counter.soc()),
        sample: *batch.entries().last().unwrap(),
        average_uv: Some(h.run(c.average(&mut b, &h)).unwrap().voltage_uv),
    };
    let ctx = event(0, USB);
    let r = soc.observe(ctx, estimate).unwrap();
    assert_eq!(r.monotonic, 91);
    b.target::<Gauge>(PAGE).unwrap().inject(Fault::Fail(0xbf));
    assert!(h.run(c.set_soc(&mut b, &h, r.monotonic)).is_err());
    h.run(c.set_soc(&mut b, &h, r.monotonic)).unwrap();
    assert_eq!(
        wire::monotonic(91),
        Some(b.target::<Gauge>(PAGE).unwrap().regs[0xbf])
    );
    let mut storage = Storage::new(SDAM);
    let record = qcom_qg::Record {
        percent: r.monotonic,
        ..RECORD
    };
    b.target::<Store>(SDAM).unwrap().fail = Some(0x47);
    assert!(h.run(storage.store(&mut b, &h, record)).is_err());
    assert_eq!(h.run(storage.load(&mut b, &h)), Ok(None));
    b.target::<Store>(SDAM).unwrap().fail = None;
    h.run(storage.store(&mut b, &h, record)).unwrap();
    assert_eq!(h.run(storage.load(&mut b, &h)), Ok(Some(record)));
    assert_eq!(soc.poll(ctx).unwrap(), r);
}

proptest! {
    #[test]
    fn targets_and_steps_stay_in_range(initial in 0u8..=100,step in 1u8..=100,
               sys in 0u16..=10_000,current in any::<i32>(),voltage in any::<u32>(),
               term in 1u32..=2_147_483_647,plug in any::<bool>()){
        let power=if plug{USB}else{Power::UNPLUGGED};
        let mut cfg=Config{step,taper:Some(Taper{entry_bp:0,termination_ua:term}),discharge:true,..low()};
        cfg.voltage.as_mut().unwrap().blend=true;
        let mut tracker=Tracker::new(cfg,initial).unwrap();
        let mut prev=initial;
        for (i,ua) in [i32::MIN,current,-1,1,i32::MAX].into_iter().enumerate(){
            let mut e=estimate(sys);
            e.sample.current_ua=ua;
            e.sample.voltage_uv=voltage;
            let c=event(i as u64,power);
            let r=tracker.observe(c,e).unwrap();
            prop_assert!(r.percent<=100 && r.target<=100);
            prop_assert!(r.monotonic.abs_diff(prev)<=step);
            prop_assert!(r.next.is_none_or(|d|d>c.now));
            prop_assert!(plug||r.monotonic<=prev);
            prop_assert_eq!(tracker.poll(c).unwrap(),r);
            prev=r.monotonic;
        }
    }
}
