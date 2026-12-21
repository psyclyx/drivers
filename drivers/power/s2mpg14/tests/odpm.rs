//! ODPM calibrated current, energy, suspend and loss of interval ownership.
use core::{pin::pin, task::Poll};
use hw::{
    exec::step,
    time::{ms, s},
};
use i2c_acpm::{Config as Port, Controller as Adapter};
use i2c_acpm_model::Speedy;
use i2c_model::{PauseAfter, SimI2c};
use s2mpg14::{
    Chip::{self, S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Error, Fault, Invalid, Rail, State,
    bank::METER,
    meter::{Input, Quantity, Rate},
    ntc::{Frequency as NtcRate, Thermistors},
    odpm::{Config, Counter, Frequency, Plan, Resolution, Source},
};
use s2mpg14_model::{Bank, bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

const SETUP: Config = Config {
    internal: Rate::Hz125,
    external: Rate::Hz31_25,
    inputs: [
        Input::Supply(Rail::Buck(1)),
        Input::Supply(Rail::Buck(2)),
        Input::Supply(Rail::Ldo(2)),
        Input::Shunt(1),
        Input::Supply(Rail::Buck(1)),
        Input::Off,
        Input::Off,
        Input::Off,
        Input::Off,
        Input::Off,
        Input::Off,
        Input::Off,
    ],
    shunts_uohm: [0, 5_000, 0],
    disable_in_sleep: 3,
};

fn setup(chip: Chip) -> (Sim<FlatRegs>, SimI2c, Controller, Plan) {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(chip));
    let mut p = Controller::new(config(chip));
    h.run(p.start(&mut b, &h)).unwrap();
    meter(&mut b).snapshot_reads = 1;
    (h, b, p, Plan::new(chip, SETUP).unwrap())
}
fn meter(b: &mut SimI2c) -> &mut Bank {
    bank(&mut b.bus, METER)
}
fn inject(dev: &mut Bank) {
    dev.samples(125);
    for i in 0..12 {
        dev.sum(i, 4095 * 125);
    }
}
#[test]
fn measurement_units_and_rates() {
    let shunt = Resolution::shunt(5_000).unwrap();
    assert_eq!(shunt.milli_q30(Quantity::Current), 1_704_178_168);
    assert_eq!(shunt.filtered(Quantity::Current, 4095), Some(6_499_336));
    assert_eq!(shunt.filtered(Quantity::Power, 1 << 21), None);
    assert_eq!(Resolution::shunt(0), None);
    assert_eq!(Resolution::shunt(10), None);
    let f = |count, delta, lag| Frequency::estimate(Rate::Hz125, count, ms(delta), ms(lag));
    for (count, delta, lag, source) in [
        (19, 152, 1, Source::Short),
        (20, 0, 0, Source::Short),
        (125, 1000, 100, Source::Late),
        (874, 8000, 99, Source::Slow),
        (875, 8000, 0, Source::Measured),
        (1125, 8000, 0, Source::Measured),
        (1126, 8000, 0, Source::Fast),
    ] {
        assert_eq!(f(count, delta, lag).source(), source);
    }
    let rate = f(124, 1000, 3);
    assert_eq!(rate.microhertz(), 124_000_000);
    assert_eq!(shunt.energy_uj(1 << 41, rate), None);
    assert!(shunt.energy_uj((1 << 41) - 1, rate).is_some());
    assert!(
        Plan::new(
            Main,
            Config {
                disable_in_sleep: 1 << 12,
                ..SETUP
            }
        )
        .is_err()
    );
    for input in [
        Input::Shunt(3),
        Input::Shunt(0),
        Input::Battery,
        Input::Sense(0),
        Input::Supply(Rail::BuckD),
    ] {
        let mut cfg = SETUP;
        cfg.inputs[11] = input;
        assert!(Plan::new(Main, cfg).is_err());
    }
}

#[test]
fn sleep_gates_shared_buck_once() {
    for chip in [Main, Sub] {
        let (h, mut b, mut p, plan) = setup(chip);
        let mut counter = Counter::new(&plan);
        inject(meter(&mut b));
        h.run(counter.start(&mut p, &mut b, &h)).unwrap();
        assert_eq!(counter.deadline(), Some(h.now() + plan.max_interval()));
        let baseline = h.run(counter.refresh(&mut p, &mut b, &h)).unwrap();
        assert_eq!(baseline.samples, 0);
        assert_eq!(counter.totals_uj(), &[0; 12]);
        assert_eq!(meter(&mut b).reg[15], 3);
        h.advance(s(1));
        inject(meter(&mut b));
        let active = h.run(counter.suspend(&mut p, &mut b, &h)).unwrap();
        assert_eq!(active.frequency.source(), Source::Measured);
        assert_eq!(
            active.energy_uj[0],
            if chip == Main { 28_124 } else { 56_249 }
        );
        assert_eq!(&meter(&mut b).reg[0x11..0x16], &[0, 0, 0x22, 0x5d, 1]);
        assert_eq!(meter(&mut b).reg[15], 1);
        assert_eq!(
            h.run(counter.suspend(&mut p, &mut b, &h)),
            Err(Invalid::State.into())
        );
        h.advance(s(1));
        inject(meter(&mut b));
        let sleep = h.run(counter.resume(&mut p, &mut b, &h)).unwrap();
        let mut expected = active.energy_uj;
        expected[..2].fill(0);
        assert_eq!(sleep.energy_uj, expected);
        assert_eq!(&meter(&mut b).reg[0x11..0x16], &[1, 2, 0x22, 0x5d, 1]);
        assert_eq!(meter(&mut b).reg[15], 3);
        assert_eq!(counter.totals_uj()[0], active.energy_uj[0]);
        assert_eq!(counter.totals_uj()[4], 2 * active.energy_uj[4]);
        assert_eq!(
            h.run(counter.resume(&mut p, &mut b, &h)),
            Err(Invalid::State.into())
        );
        assert_eq!(
            h.run(counter.refresh(&mut p, &mut b, &h))
                .unwrap()
                .energy_uj,
            [0; 12]
        );
    }
}

#[test]
fn stale_deadline_and_zero_count_keep_totals() {
    let (h, mut b, mut p, plan) = setup(Main);
    let mut c = Counter::new(&plan);
    h.run(c.start(&mut p, &mut b, &h)).unwrap();
    meter(&mut b).sum(3, 59);
    assert_eq!(
        h.run(c.refresh(&mut p, &mut b, &h)),
        Err(Fault::Interval.into())
    );
    assert_eq!(c.totals_uj(), &[0; 12]);
    assert_eq!(c.deadline(), None);
    h.run(c.start(&mut p, &mut b, &h)).unwrap();
    h.advance(plan.max_interval() + ms(1));
    inject(meter(&mut b));
    assert_eq!(
        h.run(c.refresh(&mut p, &mut b, &h)),
        Err(Fault::Interval.into())
    );
    assert_eq!(c.totals_uj(), &[0; 12]);
    assert_eq!(c.deadline(), None);
    let bad = Plan::new(Sub, SETUP).unwrap();
    let before = b.transfers;
    assert_eq!(
        h.run(Counter::new(&bad).start(&mut p, &mut b, &h)),
        Err(Invalid::Setting.into())
    );
    assert_eq!(b.transfers, before);
}

#[test]
fn lost_conversion_reply_is_drained() {
    let (h, mut b, mut p, plan) = setup(Sub);
    let mut c = Counter::new(&plan);
    h.run(c.start(&mut p, &mut b, &h)).unwrap();
    inject(meter(&mut b));
    meter(&mut b).stall = true;
    assert!(matches!(
        h.run(c.refresh(&mut p, &mut b, &h)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.deadline(), None);
    assert!(matches!(
        h.run(c.start(&mut p, &mut b, &h)),
        Err(Error::Timeout { .. })
    ));
    assert_eq!(c.totals_uj(), &[0; 12]);
    meter(&mut b).stall = false;
    h.run(c.start(&mut p, &mut b, &h)).unwrap();
    assert_eq!(h.run(c.refresh(&mut p, &mut b, &h)).unwrap().samples, 0);
    h.advance(s(1));
    inject(meter(&mut b));
    let interval = h.run(c.refresh(&mut p, &mut b, &h)).unwrap();
    assert_eq!(interval.samples, 125);
    assert_eq!(c.totals_uj(), &interval.energy_uj);
}

#[test]
fn reject_silent_mux_and_filter_writes() {
    let (h, mut b, mut p, plan) = setup(Sub);
    let mut c = Counter::new(&plan);
    meter(&mut b).ignore = Some(0x11);
    assert_eq!(
        h.run(c.start(&mut p, &mut b, &h)),
        Err(Fault::Readback(0x11).into())
    );
    assert_eq!(c.deadline(), None);
    assert_eq!(meter(&mut b).reg[8] & 3, 0);
    h.run(c.start(&mut p, &mut b, &h)).unwrap();
    meter(&mut b).ignore = Some(0x0e);
    assert_eq!(
        h.run(c.filtered(&mut p, &mut b, &h, Quantity::Current)),
        Err(Fault::Readback(0x0e).into())
    );
    meter(&mut b).reg[0xb7..0xba].copy_from_slice(&[0xff, 0x0f, 0xe0]);
    let at = h.now();
    let values = h
        .run(c.filtered(&mut p, &mut b, &h, Quantity::Current))
        .unwrap();
    assert_eq!(h.now() - at, ms(8));
    assert_eq!(values[3], 6_499_336);
    assert_eq!(meter(&mut b).reg[0xb], 0);
    assert_eq!(meter(&mut b).reg[0xd], 0xff);
    assert!(c.deadline().is_some());
}

#[test]
fn interrupted_ownership_and_recovery() {
    let mut cuts = 0;
    for stage in 0..4 {
        for n in 1..=80 {
            let (h, mut b, mut p, plan) = setup(Main);
            let mut c = Counter::new(&plan);
            if stage > 0 {
                h.run(c.start(&mut p, &mut b, &h)).unwrap();
            }
            if stage == 3 {
                h.run(c.suspend(&mut p, &mut b, &h)).unwrap();
            }
            h.advance(s(1));
            inject(meter(&mut b));
            let mut pause = PauseAfter::new(&mut b, n);
            let result = step(pin!(async {
                match stage {
                    0 => c.start(&mut p, &mut pause, &h).await,
                    1 => c.refresh(&mut p, &mut pause, &h).await.map(drop),
                    2 => c.suspend(&mut p, &mut pause, &h).await.map(drop),
                    _ => c.resume(&mut p, &mut pause, &h).await.map(drop),
                }
            }));
            if let Poll::Ready(r) = result {
                r.unwrap();
                println!("ODPM stage {stage} {} transfers", n - 1);
                break;
            }
            assert!(n < 80);
            cuts += 1;
            assert_eq!(c.deadline(), None);
            let committed = *c.totals_uj();
            if committed != [0; 12] {
                // Only a completed active interval before a suspended
                // route change can be committed on an interrupted call.
                assert_eq!(stage, 2);
                assert!(committed[..5].iter().all(|&v| v > 0));
            }
            assert_eq!(
                h.run(c.refresh(&mut p, &mut b, &h)),
                Err(Invalid::State.into())
            );
            h.run(c.start(&mut p, &mut b, &h)).unwrap();
            assert_eq!(meter(&mut b).reg[15], 3);
            assert_eq!(h.run(c.refresh(&mut p, &mut b, &h)).unwrap().samples, 0);
            assert_eq!(c.totals_uj(), &committed);
        }
    }
    assert!(cuts > 80);
}

#[test]
fn power_reset_refills_thermistors() {
    let (h, mut b, mut p, _) = setup(Sub);
    let ntc = Thermistors {
        enabled: 1,
        rate: NtcRate::Hz10,
        coefficients: [0x29; 8],
    };
    h.run(p.configure_ntc(&mut b, &h, ntc)).unwrap();
    meter(&mut b).ntc[0] = (0x47d, ms(76));
    inject(meter(&mut b));
    let at = h.now();
    h.run(p.reset_meter(&mut b, &h)).unwrap();
    assert!(h.now() - at >= ms(100));
    assert_eq!(h.run(p.ntc_code(&mut b, &h, 0)), Ok(0x47d));
    assert_eq!(&meter(&mut b).reg[0x29..0x31], &ntc.coefficients);
    assert_eq!(
        h.run(p.accumulate(&mut b, &h, Rate::Hz125.acquisition()))
            .unwrap()
            .count,
        0
    );
    let mut pause = PauseAfter::new(&mut b, 5);
    assert!(step(pin!(p.reset_meter(&mut pause, &h))).is_pending());
    assert_eq!(p.state(), State::Thermistors);
    h.run(p.recover_ntc(&mut b, &h)).unwrap();
    assert_eq!(p.state(), State::Running);
    assert_eq!(meter(&mut b).reg[10], 0);
    assert_eq!(&meter(&mut b).reg[0x29..0x31], &ntc.coefficients);
}
#[test]
fn firmware_failures() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut fw = Speedy::default().with(1, bus(Sub));
    let port = Port { channel: 1 };
    let mut p = Controller::new(config(Sub));
    let plan = Plan::new(Sub, SETUP).unwrap();
    let mut c = Counter::new(&plan);
    let mut b = Adapter::new(&mut fw, port).unwrap();
    h.run(p.start(&mut b, &h)).unwrap();

    let mut completed = false;
    for n in 0..32 {
        let mut b = Adapter::new(&mut fw, port).unwrap();
        h.run(c.start(&mut p, &mut b, &h)).unwrap();
        h.advance(s(1));
        inject(bank(fw.buses.get_mut(&1).unwrap(), METER));
        fw.failure = Some((fw.commands.len() + n, 1));
        let mut b = Adapter::new(&mut fw, port).unwrap();
        let result = h.run(c.refresh(&mut p, &mut b, &h));
        if let Ok(frame) = result {
            assert_eq!(frame.samples, 125);
            assert!(frame.energy_uj[0] > 0);
            assert_eq!(c.totals_uj(), &frame.energy_uj);
            println!("ODPM ACPM {n} failures");
            completed = true;
            break;
        }
        assert!(matches!(result, Err(Error::Device(Fault::Bus(_)))));
        assert_eq!(c.deadline(), None);
        assert_eq!(c.totals_uj(), &[0; 12]);
    }
    assert!(completed);
}

#[test]
fn futures() {
    gs_acpm_model::with_queue::<4>(|ch| {
        let h = hw::NopHal;
        let mut p = Controller::new(config(Sub));
        let plan = Plan::new(Sub, SETUP).unwrap();
        let mut c = Counter::new(&plan);
        let mut b = Adapter::new(ch, Port { channel: 1 }).unwrap();
        macro_rules! report {
            ($method:ident) => {{
                let f = c.$method(&mut p, &mut b, &h);
                hw::testing::assert_send(&f);
                println!("{} {}", stringify!($method), size_of_val(&f));
            }};
        }
        report!(start);
        report!(refresh);
        report!(suspend);
        report!(resume);
    });
}

#[test]
fn calibrated_energy_for_all_outputs() {
    let nominal = Frequency::estimate(Rate::Hz125, 125, s(1), ms(0));
    let mut count = 0;
    for chip in [Main, Sub] {
        for desc in chip.rails() {
            let scale = chip.scale(desc.rail).unwrap();
            let res = Resolution::internal(scale);
            let codes = 4095u64;
            for q in [Quantity::Power, Quantity::Current] {
                let measured = res.filtered(q, codes as u32).unwrap();
                let ideal = scale.mean(q, codes, 1).unwrap();
                assert!(measured <= ideal && ideal - measured <= 1);
            }
            assert_eq!(
                res.energy_uj(codes * 125, nominal),
                res.filtered(Quantity::Power, codes as u32)
            );
            count += 1;
        }
    }
    assert_eq!(count, 79);
}
