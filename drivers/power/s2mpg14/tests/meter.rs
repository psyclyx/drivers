//! Power metering and thermistor acquisition.
use hw::time::ms;
use i2c_model::SimI2c;
use s2mpg14::{
    Chip, Controller, Error, Fault, Invalid, Rail, Wait,
    bank::METER,
    meter::{Filter, Input, Meter, Quantity, Rate},
    ntc::{Frequency, Thermistors, Trips},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::Curve;
const CHIP: Chip = Chip::S2mpg15;
const PLAN: Meter = Meter {
    internal: Rate::Hz125,
    external: Rate::Hz31_25,
    bucks: 0xfff,
    external_mask: 3,
    current_acc: 0x412,
    current_lpf: 0x832,
    inputs: [
        Input::Supply(Rail::Buck(1)),
        Input::Supply(Rail::BuckD),
        Input::Supply(Rail::BuckA),
        Input::Supply(Rail::BuckC),
        Input::Supply(Rail::Boost),
        Input::Sense(1),
        Input::Shunt(2),
        Input::Off,
        Input::Battery,
        Input::Supply(Rail::Ldo(10)),
        Input::Supply(Rail::Ldo(23)),
        Input::Supply(Rail::Ldo(29)),
    ],
};
const SENSORS: Thermistors = Thermistors {
    enabled: 0x81,
    rate: Frequency::Hz10,
    coefficients: [0x22; 8],
};
fn setup() -> (Sim<FlatRegs>, SimI2c, Controller) {
    setup_with(s2mpg14::Timeouts::LINUX)
}
fn setup_with(timeouts: s2mpg14::Timeouts) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(CHIP));
    let mut p = Controller::new(s2mpg14::Config {
        timeouts,
        ..config(CHIP)
    });
    sim.run(p.start(&mut b, &sim)).unwrap();
    bank(&mut b.bus, METER).reg[0x11] = 0x80;
    sim.run(p.configure_meter(&mut b, &sim, &PLAN)).unwrap();
    (sim, b, p)
}
#[test]
fn modes_and_scales() {
    let (sim, mut b, mut p) = setup();
    let regs = bank(&mut b.bus, METER).reg;
    assert_eq!(
        &regs[8..=16],
        &[0x13, 0x1a, 0, 0x12, 0x84, 0x32, 8, 0xff, 15]
    );
    assert_eq!(
        &regs[0x11..0x1d],
        &[0x81, 13, 14, 15, 16, 29, 94, 0, 31, 42, 55, 61]
    );
    let before = b.transfers;
    let bad = Meter {
        external: Rate::Hz1000,
        ..PLAN
    };
    assert_eq!(
        sim.run(p.configure_meter(&mut b, &sim, &bad)),
        Err(Error::Invalid(Invalid::Sample))
    );
    assert_eq!(b.transfers, before);
    let buck = CHIP.scale(Rail::Buck(1)).unwrap();
    assert_eq!(buck.mean(Quantity::Current, 4095, 1), Some(9_000_000));
    assert_eq!(buck.mean(Quantity::Power, 8190, 2), Some(56_250));
    assert_eq!(buck.mean(Quantity::Current, 0, 0), None);
    assert_eq!(buck.mean(Quantity::Power, 1 << 41, 1), None);
    assert_eq!(
        CHIP.scale(Rail::Ldo(9))
            .unwrap()
            .mean(Quantity::Current, 4095, 1),
        Some(150_000)
    );
}
#[test]
fn snapshot() {
    let (sim, mut b, mut p) = setup();
    let dev = bank(&mut b.bus, METER);
    for index in 0..12 {
        dev.sum(index, ((index + 1) as u64) | (1 << 40) | (1 << 46));
    }
    dev.samples(0xf1_6543);
    dev.reg[0xcf..=0xd1].copy_from_slice(&[0x31, 0x72, 0xe5]);
    sim.run(p.filter(
        &mut b,
        &sim,
        11,
        Filter {
            coefficient: 28,
            warning: 43,
        },
    ))
    .unwrap();
    assert_eq!(bank(&mut b.bus, METER).reg[0x28], 28);
    assert_eq!(bank(&mut b.bus, METER).reg[0x3c], 43);
    assert_eq!(sim.run(p.filtered(&mut b, &sim, 11)), Ok(0x0005_7231));
    let bound = PLAN.internal.acquisition();
    let data = sim.run(p.accumulate(&mut b, &sim, bound)).unwrap();
    assert_eq!(data.count, 0x0001_6543);
    assert_eq!(
        data.sum,
        core::array::from_fn(|i| (1 << 40) | (i + 1) as u64)
    );
    bank(&mut b.bus, METER).stall = true;
    let result = sim
        .run_within(ms(9), p.accumulate(&mut b, &sim, bound))
        .unwrap();
    assert!(matches!(
        result,
        Err(Error::Timeout {
            waiting_for: Wait::Snapshot,
            ..
        })
    ));
    bank(&mut b.bus, METER).stall = false;
    sim.run(p.reset_meter(&mut b, &sim)).unwrap();
    assert_eq!(
        sim.run(p.accumulate(&mut b, &sim, bound)).unwrap().sum,
        [0; 12]
    );
}
#[test]
fn ntc_shares_control_register() {
    let (sim, mut b, mut p) = setup();
    let before = sim.now();
    sim.run(p.configure_ntc(&mut b, &sim, SENSORS)).unwrap();
    assert!(sim.now().since(before) >= ms(50));
    let regs = bank(&mut b.bus, METER).reg;
    assert_eq!(&regs[8..=12], &[0xf3, 0x1a, 0x81, 0x12, 4]);
    assert_eq!(&regs[0x29..0x31], &[0x22; 8]);
    let curve = Curve::new(&[
        (3840, -20_000),
        (2560, 20_000),
        (1280, 60_000),
        (320, 90_000),
    ])
    .unwrap();
    assert_eq!(sim.run(p.ntc_code(&mut b, &sim, 7)), Ok(0x800));
    bank(&mut b.bus, METER).reg[0xe2..=0xe3].fill(0);
    assert_eq!(
        sim.run(p.ntc_code(&mut b, &sim, 7)),
        Err(Error::Device(Fault::Sample))
    );
    bank(&mut b.bus, METER).reg[0xe2..=0xe3].copy_from_slice(&[128, 0xf7]);
    assert_eq!(sim.run(p.temperature(&mut b, &sim, 7, curve)), Ok(40_000));
    let mut sensor = s2mpg14::ntc::Thermometer {
        pmic: &p,
        index: 7,
        curve,
    };
    assert_eq!(
        sim.run(thermal::Sensor::temperature(&mut sensor, &mut b, &sim)),
        Ok(40_000)
    );
    let limits = Trips {
        low: 0,
        high: 50_000,
        fault: 90_000,
    };
    sim.run(p.trips(&mut b, &sim, 7, curve, limits)).unwrap();
    let regs = bank(&mut b.bus, METER).reg;
    assert_eq!((regs[0x54], regs[0x44], regs[0x4c]), (200, 100, 20));
    assert_eq!(
        Trips {
            low: 49_999,
            ..limits
        }
        .codes(curve),
        Err(Error::Invalid(Invalid::Trip))
    );
    bank(&mut b.bus, METER).refuse = Some(0x0c);
    assert!(sim.run(p.configure_ntc(&mut b, &sim, SENSORS)).is_err());
    assert_eq!(bank(&mut b.bus, METER).reg[10], 0);
    assert_eq!(bank(&mut b.bus, METER).reg[12] & 15, 4);
}

#[test]
fn acquisition_delays() {
    use hw::time::us;
    let mut timing = s2mpg14::Timeouts::LINUX;
    timing.ntc_step = us(210);
    timing.ntc_enable = ms(57);
    timing.meter_reset = us(8);
    let (sim, mut b, mut p) = setup_with(timing);
    let before = sim.now();
    sim.run(p.reset_meter(&mut b, &sim)).unwrap();
    assert_eq!(sim.now().since(before), us(8));
    let before = sim.now();
    sim.run(p.configure_ntc(&mut b, &sim, SENSORS)).unwrap();
    assert_eq!(sim.now().since(before), us(57_630));
}

#[test]
fn cancelled_ntc_restores_shared_meter() {
    use i2c_model::PauseAfter;
    use s2mpg14::State;
    let mut timing = s2mpg14::Timeouts::LINUX;
    timing.ntc_step = ms(0);
    timing.ntc_enable = ms(0);
    let mut count = 0;
    for nth in 1..64 {
        let (sim, mut b, mut p) = setup_with(timing);
        let meter = bank(&mut b.bus, METER);
        let coefficients = [0x4b, 0x18, 6, 44, 55, 66, 77, 88];
        meter.reg[0x29..0x31].copy_from_slice(&coefficients);
        let mut paused = PauseAfter::new(&mut b, nth);
        let result = {
            let mut future = core::pin::pin!(p.configure_ntc(&mut paused, &sim, SENSORS));
            hw::exec::step(future.as_mut())
        };
        if result.is_ready() {
            assert_eq!(result, core::task::Poll::Ready(Ok(())));
            break;
        }
        count += 1;
        if p.state() == State::Thermistors {
            assert_eq!(
                sim.run(p.reset_meter(&mut b, &sim)),
                Err(Error::Invalid(Invalid::State))
            );
            // Interrupt a restore too, then retry just as a host exiting a power state would.
            {
                let mut paused = PauseAfter::new(&mut b, 2);
                let mut future = core::pin::pin!(p.recover_ntc(&mut paused, &sim));
                assert!(hw::exec::step(future.as_mut()).is_pending());
            }
            assert_eq!(p.state(), State::Thermistors);
            match nth % 3 {
                0 => sim.run(p.recover_ntc(&mut b, &sim)).unwrap(),
                1 => {
                    sim.run(p.start(&mut b, &sim)).unwrap();
                }
                _ => {
                    sim.run(p.stop(&mut b, &sim)).unwrap();
                    sim.run(p.start(&mut b, &sim)).unwrap();
                }
            }
        }
        assert_eq!(p.state(), State::Running);
        let meter = bank(&mut b.bus, METER);
        assert_eq!(meter.reg[8], 0x13);
        assert_eq!(meter.reg[10], 0);
        assert_eq!(meter.reg[12] & 15, 4);
        assert_eq!(&meter.reg[0x29..0x31], &coefficients);
        sim.run(p.configure_ntc(&mut b, &sim, SENSORS)).unwrap();
    }
    assert!((12..63).contains(&count));
    println!("{count} thermistor cancellation points");
}

#[test]
fn lost_ntc_write_and_restore() {
    use s2mpg14::State;
    let (sim, mut b, mut p) = setup();
    bank(&mut b.bus, METER).ignore = Some(8);
    assert_eq!(
        sim.run(p.configure_ntc(&mut b, &sim, SENSORS)),
        Err(Error::Device(Fault::Readback(8)))
    );
    assert_eq!(p.state(), State::Running);
    assert_eq!(bank(&mut b.bus, METER).reg[8], 0x13);
    {
        let mut enable = core::pin::pin!(p.configure_ntc(&mut b, &sim, SENSORS));
        assert!(hw::exec::step(enable.as_mut()).is_pending());
    }
    bank(&mut b.bus, METER).refuse = Some(10);
    assert!(sim.run(p.stop(&mut b, &sim)).is_err());
    assert_eq!(p.state(), State::Thermistors);
    sim.run(p.stop(&mut b, &sim)).unwrap();
    assert_eq!(p.state(), State::Stopped);
}

#[test]
fn delayed_inputs_share_a_budget() {
    let cfg = s2mpg14::Timeouts {
        ntc_ready: hw::Bound::new(ms(120), ms(30)),
        ntc_step: ms(0),
        ntc_enable: ms(0),
        ..s2mpg14::Timeouts::LINUX
    };
    let (h, mut b, mut p) = setup_with(cfg);
    let meter = bank(&mut b.bus, METER);
    meter.ntc[0] = (0x777, ms(75));
    meter.ntc[7] = (0x30a, ms(119));
    meter.ntc[6] = (0, ms(0)); // No wait for disabled inputs.
    let at = h.now();
    h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
    assert_eq!(h.now() - at, ms(120));
    assert_eq!(h.run(p.ntc_code(&mut b, &h, 0)), Ok(0x777));
    assert_eq!(h.run(p.ntc_code(&mut b, &h, 7)), Ok(0x30a));
    bank(&mut b.bus, METER).reg[0xe0] = 0x89;
    assert_eq!(
        h.run(p.ntc_code(&mut b, &h, 6)),
        Err(Invalid::Channel.into())
    );

    let meter = bank(&mut b.bus, METER);
    meter.ntc[7] = (0, ms(0));
    let saved = meter.reg;
    let at = h.now();
    let result = h
        .run_within(ms(125), p.configure_ntc(&mut b, &h, SENSORS))
        .unwrap();
    assert!(
        matches!(result,Err(Error::Timeout {waiting_for:Wait::Thermistors,timeout}) if timeout.last==Some(0x80))
    );
    assert_eq!(h.now() - at, ms(120));
    let meter = bank(&mut b.bus, METER);
    assert_eq!(meter.reg[10], 0);
    assert_eq!(meter.reg[8], saved[8]);
    assert_eq!(meter.reg[12], saved[12]);
    assert_eq!(&meter.reg[0x29..=0x30], &saved[0x29..=0x30]);
    assert_eq!(p.state(), s2mpg14::State::Running);
}

#[test]
fn cancel_during_first_sample() {
    let timing = s2mpg14::Timeouts {
        ntc_enable: ms(0),
        ntc_step: ms(0),
        ..s2mpg14::Timeouts::LINUX
    };
    let (h, mut b, mut p) = setup_with(timing);
    let meter = bank(&mut b.bus, METER);
    meter.ntc[0] = (0x444, ms(110));
    meter.reg[0x29..=0x30].fill(0x31);
    {
        let f = core::pin::pin!(p.configure_ntc(&mut b, &h, SENSORS));
        assert!(hw::exec::step(f).is_pending());
    }
    assert_eq!(p.state(), s2mpg14::State::Thermistors);
    let meter = bank(&mut b.bus, METER);
    assert_eq!(&meter.reg[0x29..=0x30], &[0x80; 8]);
    assert_eq!(meter.reg[8] & 1, 1);
    h.run(p.recover_ntc(&mut b, &h)).unwrap();
    h.advance(ms(140));
    assert_eq!(
        h.run(p.ntc_code(&mut b, &h, 0)),
        Err(Invalid::Channel.into())
    );
    let meter = bank(&mut b.bus, METER);
    assert_eq!(meter.reg[10], 0);
    assert_eq!(&meter.reg[0x29..=0x30], &[0x31; 8]);
    assert_eq!(&meter.reg[0xd4..=0xd5], &[0; 2]);
}

#[test]
fn fail_before_unpaced_wait() {
    let bad = hw::Bound::new(ms(1), ms(0));
    let (h, mut b, mut p) = setup_with(s2mpg14::Timeouts {
        ntc_ready: bad,
        ..s2mpg14::Timeouts::LINUX
    });
    let at = b.transfers;
    assert_eq!(
        h.run(p.configure_ntc(&mut b, &h, SENSORS)),
        Err(Invalid::Sample.into())
    );
    assert_eq!(
        h.run(p.accumulate(&mut b, &h, bad)),
        Err(Invalid::Sample.into())
    );
    assert_eq!(b.transfers, at);
}

#[test]
fn interpolation_and_trip_readback() {
    let (h, mut b, mut p) = setup();
    let meter = bank(&mut b.bus, METER);
    meter.ntc[0] = (64, ms(0));
    h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
    let curve = Curve::new(&[(65, -4), (62, 0), (47, 8), (32, 16), (16, 32)]).unwrap();
    assert_eq!(h.run(p.temperature(&mut b, &h, 0, curve)), Ok(-2));
    let window = Trips {
        low: -2,
        high: 8,
        fault: 32,
    };
    assert_eq!(window.codes(curve), Ok([3, 2, 1]));
    for at in [0x4d, 0x3d, 0x45] {
        bank(&mut b.bus, METER).ignore = Some(at);
        assert_eq!(
            h.run(p.trips(&mut b, &h, 0, curve, window)),
            Err(Fault::Readback(at).into())
        );
    }
    h.run(p.trips(&mut b, &h, 0, curve, window)).unwrap();
    let reg = bank(&mut b.bus, METER).reg;
    assert_eq!([reg[0x4d], reg[0x3d], reg[0x45]], [3, 2, 1]);
}

#[test]
fn transient_high_reporting_preserves_measurements() {
    use s2mpg14::ntc::{Monitor, Thermometer};
    let (h, mut b, mut p) = setup();
    h.run(p.configure_ntc(&mut b, &h, SENSORS)).unwrap();
    let curve = Curve::new(&[(2048, 20_000), (256, 120_000), (128, 132_000)]).unwrap();
    let mut sensor = Thermometer {
        pmic: &p,
        index: 0,
        curve,
    };
    let mut high = Monitor::new(Thermometer { ..sensor }, 131_000, Monitor::LINUX_HOLD);
    assert_eq!(h.run(high.read(&mut b, &h)).unwrap().reported, 20_000);
    bank(&mut b.bus, METER).reg[0xd4..=0xd5].copy_from_slice(&[128, 0]);
    let first = h.run(high.read(&mut b, &h)).unwrap();
    assert_eq!(
        (first.raw, first.temperature, first.reported),
        (128, 132_000, 20_000)
    );
    assert_eq!(
        h.run(thermal::Sensor::temperature(&mut sensor, &mut b, &h)),
        Ok(132_000)
    );
    h.advance(ms(29_999));
    assert_eq!(h.run(high.read(&mut b, &h)), Ok(first));
    h.advance(ms(1));
    assert_eq!(h.run(high.read(&mut b, &h)).unwrap().reported, 132_000);
    assert_eq!(high.history().next().unwrap().count, 3);
    let mut initial = Monitor::new(sensor, 131_000, Monitor::LINUX_HOLD);
    assert_eq!(h.run(initial.read(&mut b, &h)).unwrap().reported, 132_000);
    for code in 130..138 {
        bank(&mut b.bus, METER).reg[0xd4] = code;
        h.run(high.read(&mut b, &h)).unwrap();
    }
    bank(&mut b.bus, METER).reg[0xd4] = 0;
    assert_eq!(h.run(high.read(&mut b, &h)), Err(Fault::Sample.into()));
    assert_eq!(
        high.history().map(|x| x.raw).collect::<Vec<_>>(),
        vec![137, 136, 135, 134, 133]
    );
}

fn linear() -> Curve<'static> {
    Curve::new(&[(4080, 0), (16, 4064)]).unwrap()
}

#[test]
fn passive_warnings() {
    use thermal::{Trip, Window};
    let (sim, mut adapter, mut pmic) = setup();
    let curve = linear();
    let edges = [
        Trip {
            temperature: 1280,
            hysteresis: 320,
        },
        Trip {
            temperature: 2560,
            hysteresis: 320,
        },
    ];
    sim.run(pmic.configure_ntc(
        &mut adapter,
        &sim,
        Thermistors {
            enabled: 0x81,
            ..SENSORS
        },
    ))
    .unwrap();
    let meter = bank(&mut adapter.bus, METER);
    assert!(!meter.thermistor(1, 3200));
    assert!(!meter.thermistor(8, 100));
    assert!(!meter.thermistor(0, 0));
    assert!(!meter.thermistor(7, 4096));
    meter.reg[0x45..=0x4c].fill(0x2a);
    for id in [0, 7] {
        let reading = sim
            .run(pmic.temperature(&mut adapter, &sim, id, curve))
            .unwrap();
        assert_eq!(reading, 2032);
        sim.run(pmic.ntc_warnings(
            &mut adapter,
            &sim,
            id,
            curve,
            Window::around(reading, &edges),
        ))
        .unwrap();
    }
    let meter = bank(&mut adapter.bus, METER);
    assert_eq!(meter.reg[0x45..=0x4c], [0x2a; 8]);
    assert!(meter.thermistor(7, 2048));
    assert!(meter.thermistor(0, 2048));
    assert_eq!(
        sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
        (0, 0)
    );
    let meter = bank(&mut adapter.bus, METER);
    assert!(meter.thermistor(7, 1520));
    assert!(meter.thermistor(0, 3120));
    assert_eq!(
        sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
        (0x80, 1)
    );
    assert_eq!(
        sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
        (0, 0)
    );
    for id in [7, 0] {
        let reading = sim
            .run(pmic.temperature(&mut adapter, &sim, id, curve))
            .unwrap();
        let window = Window::around(reading, &edges);
        sim.run(pmic.ntc_warnings(&mut adapter, &sim, id, curve, window))
            .unwrap();
    }
    let meter = bank(&mut adapter.bus, METER);
    assert_eq!((meter.reg[0x4d], meter.reg[0x3d]), (255, 175));
    assert_eq!((meter.reg[0x54], meter.reg[0x44]), (115, 1));
    assert_eq!(meter.reg[0x45..=0x4c], [0x2a; 8]);
    assert!(meter.thermistor(7, 1520));
    assert!(meter.thermistor(0, 3120));
    assert_eq!(
        sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
        (0, 0)
    );
    sim.run(pmic.ntc_fault(&mut adapter, &sim, 7, curve, 3760))
        .unwrap();
    let meter = bank(&mut adapter.bus, METER);
    assert_eq!(meter.reg[0x4c], 20);
    assert_eq!((meter.reg[0x54], meter.reg[0x44]), (115, 1));
    assert_eq!(meter.reg[0x45..0x4c], [0x2a; 7]);
}

#[test]
fn interrupted_warnings() {
    use i2c_model::PauseAfter;
    use thermal::Window;
    let curve = linear();
    for (old, new) in [
        ([210, 190], [60, 40]),
        ([60, 40], [210, 190]),
        ([90, 40], [80, 50]),
    ] {
        let temp = |v: u8| Some(4080 - i32::from(v) * 16);
        let window = Window {
            low: temp(new[0]),
            high: temp(new[1]),
        };
        for cut in 1..=5 {
            let (sim, mut adapter, mut pmic) = setup();
            let regs = &mut bank(&mut adapter.bus, METER).reg;
            regs[0x4f] = old[0];
            regs[0x3f] = old[1];
            regs[0x47] = 17;
            {
                let mut bus = PauseAfter::new(&mut adapter, cut);
                let future = core::pin::pin!(pmic.ntc_warnings(&mut bus, &sim, 2, curve, window));
                assert!(hw::exec::step(future).is_pending());
            }
            let regs = bank(&mut adapter.bus, METER).reg;
            assert!(regs[0x4f] > regs[0x3f]);
            assert_eq!(regs[0x47], 17);
            sim.run(pmic.ntc_warnings(&mut adapter, &sim, 2, curve, window))
                .unwrap();
            let regs = bank(&mut adapter.bus, METER).reg;
            assert_eq!([regs[0x4f], regs[0x3f]], new);
            assert_eq!(regs[0x47], 17);
        }
    }
    for cut in 1..=2 {
        let (sim, mut adapter, mut pmic) = setup();
        let mut bus = PauseAfter::new(&mut adapter, cut);
        assert!(
            hw::exec::step(core::pin::pin!(
                pmic.ntc_fault(&mut bus, &sim, 0, curve, 3904)
            ))
            .is_pending()
        );
        sim.run(pmic.ntc_fault(&mut adapter, &sim, 0, curve, 3904))
            .unwrap();
        assert_eq!(bank(&mut adapter.bus, METER).reg[0x45], 11);
    }
}

#[test]
fn invalid_warnings() {
    use thermal::Window;
    let (sim, mut adapter, mut pmic) = setup();
    let curve = linear();
    let at = adapter.transfers;
    let bad = Err(Error::Invalid(Invalid::Trip));
    for (low, high) in [
        (Some(1440), Some(1440)),
        (Some(1025), Some(1030)),
        (Some(-1), None),
        (None, Some(4200)),
    ] {
        assert_eq!(
            sim.run(pmic.ntc_warnings(&mut adapter, &sim, 7, curve, Window { low, high })),
            bad
        );
    }
    assert_eq!(
        sim.run(pmic.ntc_fault(&mut adapter, &sim, 0, curve, -1)),
        bad
    );
    assert_eq!(
        sim.run(pmic.ntc_warnings(&mut adapter, &sim, 8, curve, Window::default())),
        Err(Invalid::Channel.into())
    );
    assert_eq!(adapter.transfers, at);
    // The preceding degree fraction sits on the other side of a byte boundary.
    assert_eq!(
        s2mpg14::ntc::warning_codes(
            curve,
            Window {
                low: Some(1024),
                high: Some(1030)
            }
        ),
        Ok([191, 190])
    );
    for reg in [0x4d, 0x3d] {
        bank(&mut adapter.bus, METER).ignore = Some(reg);
        assert_eq!(
            sim.run(pmic.ntc_warnings(&mut adapter, &sim, 0, curve, Window::default())),
            Err(Fault::Readback(reg).into())
        );
    }
    bank(&mut adapter.bus, METER).ignore = Some(0x45);
    assert_eq!(
        sim.run(pmic.ntc_fault(&mut adapter, &sim, 0, curve, 4000)),
        Err(Fault::Readback(0x45).into())
    );
}

proptest::proptest! {
    #[test]
    fn warnings(low in proptest::option::of(0..=4064i32),high in proptest::option::of(0..=4064i32)) {
        let byte=|t:i32|u8::try_from((4080-t)/16).unwrap();
        let pair=[byte(low.unwrap_or(0)),byte(high.unwrap_or(4064))];
        let expected=if pair[0]>pair[1]{Ok(pair)}else{Err(Invalid::Trip.into())};
        proptest::prop_assert_eq!(s2mpg14::ntc::warning_codes(linear(),thermal::Window{low,high}),expected);
    }
}

#[test]
fn watch_while_quantized() {
    use s2mpg14::ntc::{Delivery::*, Watch};
    let (sim, mut adapter, mut pmic) = setup();
    let curve = linear();
    let edge = [thermal::Trip {
        temperature: 2030,
        hysteresis: 5,
    }];
    sim.run(pmic.configure_ntc(&mut adapter, &sim, SENSORS))
        .unwrap();
    let all = pmic.enabled();
    let hot = 1 << 48;
    let cold = 1 << 56;
    let meter = bank(&mut adapter.bus, METER);
    meter.reg[0x45] = 42;
    let observe = |code, low, high| {
        let plan = Watch::plan(code, curve, &edge).unwrap();
        assert_eq!((plan.cold, plan.hot), (low, high));
        plan
    };
    for (code, low, high) in [
        (2200, Disabled, Interrupt),
        (2059, Disabled, Poll),
        (2052, Poll, Poll),
        (2049, Poll, Disabled),
        (1800, Interrupt, Disabled),
    ] {
        assert!(bank(&mut adapter.bus, METER).thermistor(0, code));
        let next = sim
            .run(pmic.watch_ntc(&mut adapter, &sim, 0, curve, &edge))
            .unwrap();
        assert_eq!(next, observe(code, low, high));
        assert_eq!(next.needs_poll(), low == Poll || high == Poll);
        assert_eq!(pmic.enabled() & hot != 0, high == Interrupt);
        assert_eq!(pmic.enabled() & cold != 0, low == Interrupt);
        assert_eq!(pmic.enabled() | hot | cold, all);
        let meter = bank(&mut adapter.bus, METER);
        assert_eq!(meter.reg[6] & 1, u8::from(high != Interrupt));
        assert_eq!(meter.reg[7] & 1, u8::from(low != Interrupt));
        assert_eq!(meter.reg[0x45], 42);
        sim.run(pmic.events(&mut adapter, &sim)).unwrap();
        assert!(bank(&mut adapter.bus, METER).thermistor(0, code));
        assert_eq!(
            sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
            (0, 0)
        );
    }
    let none = sim
        .run(pmic.watch_ntc(&mut adapter, &sim, 0, curve, &[]))
        .unwrap();
    assert!(!none.needs_poll());
    assert_eq!(pmic.enabled(), all & !(hot | cold));
    for raw in [0, 4096, u16::MAX] {
        assert_eq!(Watch::plan(raw, curve, &edge), Err(Invalid::Sample.into()));
    }
}

#[test]
fn watch_cancel() {
    use i2c_model::PauseAfter;
    use s2mpg14::{State, ntc::Delivery::*};
    let curve = linear();
    let edges = [thermal::Trip {
        temperature: 2040,
        hysteresis: 10,
    }];
    let mut count = 0;
    for cut in 1..40 {
        let (sim, mut adapter, mut pmic) = setup();
        sim.run(pmic.configure_ntc(&mut adapter, &sim, SENSORS))
            .unwrap();
        let all = pmic.enabled();
        bank(&mut adapter.bus, METER).reg[0x45] = 17;
        let outcome = {
            let mut bus = PauseAfter::new(&mut adapter, cut);
            hw::exec::step(core::pin::pin!(
                pmic.watch_ntc(&mut bus, &sim, 0, curve, &edges)
            ))
        };
        if let core::task::Poll::Ready(plan) = outcome {
            assert_eq!(plan.unwrap().cold, Poll);
            break;
        }
        count += 1;
        assert_eq!(pmic.enabled(), all);
        if pmic.state() != State::Running {
            sim.run(pmic.start(&mut adapter, &sim)).unwrap();
        }
        let watch = sim
            .run(pmic.watch_ntc(&mut adapter, &sim, 0, curve, &edges))
            .unwrap();
        assert_eq!((watch.cold, watch.hot), (Poll, Interrupt));
        assert_eq!(pmic.enabled(), all & !(1 << 56));
        let meter = bank(&mut adapter.bus, METER);
        assert_eq!(
            [meter.reg[0x4d], meter.reg[0x3d], meter.reg[0x45]],
            [128, 127, 17]
        );
        assert!(meter.thermistor(0, 2047));
        assert_eq!(
            sim.run(pmic.events(&mut adapter, &sim)).unwrap().ntc(),
            (1, 0)
        );
    }
    assert_eq!(count, 16);
}

proptest::proptest! {
    #[test]
    fn delivery(code in 16u16..=4080,t in 0..=4064i32,h in 0..=4064u32){
        use s2mpg14::ntc::{Watch,Delivery::*};
        let trip=thermal::Trip{temperature:t,hysteresis:h.min(t.cast_unsigned())};
        let plan=Watch::plan(code,linear(),&[trip]).unwrap();
        let low=t-i32::try_from(trip.hysteresis).unwrap();
        let temp=4080-i32::from(code);
        let cb=(4080-low)/16;
        let hb=(4080-t)/16;
        let value=i32::from(code)/16;
        let cold=if low>=temp {Disabled} else if cb>value {Interrupt}else{Poll};
        let hot=if t<=temp {Disabled} else if hb<value {Interrupt}else{Poll};
        proptest::prop_assert_eq!(plan.temperature,temp);
        proptest::prop_assert_eq!(plan.cold,cold);
        proptest::prop_assert_eq!(plan.hot,hot);
    }
}
