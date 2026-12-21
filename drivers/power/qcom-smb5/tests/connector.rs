//! External CC line, paired connector thermistors, leakage and discharge.
mod analog;
mod profile;
mod transport;
use adc::{PullUp, Window};
use adc_model::{Model as Adc, ModelConfig as Electrical};
use core::{cell::Cell, num::NonZeroU8, pin::pin};
use gpio::Line;
use gpio_model::{Injection, Model as Pins, ModelConfig as Levels};
use hw::{
    Kind,
    exec::step,
    time::{ms, s},
};
use qcom_smb5::{
    Controller, Error, Fault, Input, Invalid, Role, Wait,
    connector::{
        Cause, Cooling, Detect, Discharge, Monitor, Path, Probe, Rise, Sampling, Scale, Scan, Side,
        Signal, State,
    },
    regs::{
        CHG_ENABLE, CMD_IL, CRUDE_SENSOR, OTG, RT_STS, SBU_CFG, TYPE_C_MISC, TYPE_C_MODE, VCONN,
    },
};
use qcom_smb5_model::{BANK, CONFIG, PROFILE, Page};
use sim::{DMA_BASE, FlatRegs, Sim};
use spmi::Peripheral;
use spmi_model::TargetBus;
use thermal::{Cooling as _, Curve, Zones};
type Hal = Sim<FlatRegs>;
fn page(bus: &mut TargetBus, p: Peripheral) -> &mut [u8; 256] {
    &mut bus.target::<Page>(p).unwrap().regs
}
fn setup() -> (Hal, TargetBus, Controller, Adc<4>) {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = qcom_smb5_model::bus();
    let mut ctrl = Controller::new(CONFIG);
    sim.run(ctrl.start(&mut bus, &sim)).unwrap();
    sim.run(ctrl.configure(&mut bus, &sim, PROFILE)).unwrap();
    sim.run(ctrl.enable(&mut bus, &sim, true)).unwrap();
    let adc = Adc::new(Electrical {
        inputs: [800_000, 900_000, 5_000_000, 4_100_000],
        conversion: ms(1),
    });
    (sim, bus, ctrl, adc)
}
fn probes() -> [Probe<'static, usize>; 2] {
    [0, 1].map(|channel| Probe {
        channel,
        valid: Window::new(190_000, 1_250_000).unwrap(),
        scale: Scale::Voltage,
        curve: Curve::new(analog::TABLE).unwrap(),
    })
}
fn sensors() -> Monitor<'static, usize> {
    Monitor::new(probes(), analog::LIMITS, Sampling::LINUX).unwrap()
}
fn unplug(bus: &mut TargetBus) {
    page(bus, BANK.usb)[RT_STS as usize] = 0;
    page(bus, BANK.typec)[TYPE_C_MISC as usize] = 0;
}
fn inhibited(bus: &mut TargetBus) {
    assert_eq!(page(bus, BANK.charger)[CHG_ENABLE as usize] & 1, 0);
    assert_eq!(page(bus, BANK.usb)[CMD_IL as usize] & 1, 1);
    assert_eq!(page(bus, BANK.dcdc)[OTG as usize] & 1, 0);
    assert_eq!(page(bus, BANK.typec)[VCONN as usize] & 2, 0);
    assert_eq!(
        page(bus, BANK.typec)[TYPE_C_MODE as usize] & 31,
        Role::Sink.bits()
    );
}
fn pins() -> Pins<2> {
    Pins::new(Levels {
        levels: [true, false],
        delay: ms(1),
    })
}
#[test]
fn coalesced_cable_detection() {
    let (sim, mut bus, mut ctrl, _) = setup();
    let mut io = pins();
    let mut d = Detect::new(
        Line {
            pin: 0,
            active_low: true,
        },
        Detect::<usize>::DEBOUNCE,
    );
    d.edge(sim.now());
    sim.advance(ms(45));
    d.edge(sim.now());
    sim.advance(ms(49));
    assert_eq!(sim.run(d.sample(&mut bus, &sim, &mut io)), Ok(None));
    assert_eq!(io.attempts.len(), 0);
    assert_eq!(
        sim.run(d.route(&mut ctrl, &mut bus, &sim, false)),
        Err(Fault::Unstable.into())
    );
    sim.advance(ms(1));
    io.inject(Injection::Failure(0, Kind::Timeout));
    assert_eq!(
        sim.run(d.sample(&mut bus, &sim, &mut io)),
        Err(Fault::Gpio(Kind::Timeout).into())
    );
    assert!(d.deadline().is_some());
    io.inject(Injection::Input(0, false));
    assert_eq!(
        sim.run(d.sample(&mut bus, &sim, &mut io)),
        Ok(Some(Signal {
            connected: true,
            changed: true
        }))
    );
    assert_eq!(
        sim.run(d.route(&mut ctrl, &mut bus, &sim, false)),
        Ok(Role::Dual)
    );
    io.inject(Injection::Input(0, true));
    d.edge(sim.now());
    sim.advance(ms(50));
    assert_eq!(
        sim.run(d.sample(&mut bus, &sim, &mut io)),
        Ok(Some(Signal {
            connected: false,
            changed: true
        }))
    );
    assert_eq!(
        sim.run(d.route(&mut ctrl, &mut bus, &sim, false)),
        Ok(Role::Sink)
    );
    assert_eq!(
        sim.run(d.route(&mut ctrl, &mut bus, &sim, true)),
        Ok(Role::Dual)
    );
    page(&mut bus, BANK.typec)[TYPE_C_MISC as usize] = 128;
    assert_eq!(
        sim.run(d.route(&mut ctrl, &mut bus, &sim, true)),
        Err(Fault::Water.into())
    );
}
#[test]
fn hot_connector_and_hysteresis() {
    let (sim, mut bus, mut ctrl, mut adc) = setup();
    let mut probe = sensors();
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 25_000)),
        Ok(None)
    );
    assert_eq!(probe.cached_temperature(Side::First), Some(20000));
    assert_eq!(probe.cached_temperature(Side::Second), Some(10000));
    adc.level(1, 400_000).unwrap();
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 25_000)),
        Ok(Some(Cause::Hot(Side::Second)))
    );
    assert_eq!(
        ctrl.protection(),
        (State::Blocked, Some(Cause::Hot(Side::Second)))
    );
    assert_eq!(adc.requests, [0, 1, 0, 1, 0, 1, 0, 1]);
    inhibited(&mut bus);
    assert_eq!(
        sim.run(ctrl.usb(&mut bus, &sim, Input::Current(100))),
        Err(Error::Invalid(Invalid::Conflict))
    );
    sim.run(ctrl.stop(&mut bus, &sim)).unwrap();
    sim.run(ctrl.start(&mut bus, &sim)).unwrap();
    assert_eq!(
        sim.run(ctrl.configure(&mut bus, &sim, PROFILE)),
        Err(Invalid::Conflict.into())
    );
    assert_eq!(
        sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut probe)),
        Err(Fault::Cooling.into())
    );
    unplug(&mut bus);
    adc.level(1, 500_000).unwrap();
    assert_eq!(
        sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut probe)),
        Err(Fault::Cooling.into())
    );
    adc.level(1, 600_000).unwrap();
    sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut probe))
        .unwrap();
    assert_eq!(ctrl.protection(), (State::Clear, None));
    inhibited(&mut bus);
}
#[test]
fn confirm_same_sensor_and_compare_with_pack() {
    let (sim, mut bus, mut ctrl, mut adc) = setup();
    let mut cfg = analog::LIMITS;
    cfg.rise = Some(Rise {
        window: ms(400),
        increase: 3000,
        above_pack: 12000,
    });
    let mut probe = Monitor::new(probes(), cfg, Sampling::LINUX).unwrap();
    for (channel, v) in [(0, 200_000), (1, 900_000), (0, 900_000), (1, 200_000)] {
        adc.push(channel, Ok(v));
    }
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 25000)),
        Ok(None)
    );
    sim.advance(ms(410));
    adc.level(0, 550_000).unwrap();
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 25000)),
        Ok(None)
    );
    sim.advance(ms(50));
    adc.level(0, 510_000).unwrap();
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 40000)),
        Ok(None)
    );
    assert_eq!(
        sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut probe, 25000)),
        Ok(Some(Cause::Rise(Side::First)))
    );
    assert_eq!(probe.reading().unwrap().mc, [49000, 10000]);
}
#[test]
fn divider_and_invalid_measurements() {
    let pull = PullUp::new(1_800_000, 100_000).unwrap();
    let p = Probe {
        channel: 0usize,
        valid: Window::new(100_000, 1_700_000).unwrap(),
        scale: Scale::Resistance(pull),
        curve: Curve::new(&[(200_000, 0), (100_000, 30_000), (50_000, 60_000)]).unwrap(),
    };
    assert_eq!(p.temperature(900_000), Some(30000));
    assert_eq!(p.temperature(0), None);
    assert_eq!(p.temperature(1_800_000), None);
    assert!(Monitor::new([p, p], analog::LIMITS, Sampling::LINUX).is_ok());
    let mut invalid = probes();
    invalid[0].valid = Window::new(550_000, 1_250_000).unwrap();
    assert!(Monitor::new(invalid, analog::LIMITS, Sampling::LINUX).is_err());
    for failure in [Err(Kind::Gone), Err(Kind::Timeout), Ok(0), Ok(1_800_000)] {
        let (sim, mut bus, mut ctrl, mut adc) = setup();
        let mut sensor = Monitor::new(
            probes(),
            analog::LIMITS,
            Sampling {
                samples: NonZeroU8::new(2).unwrap(),
                ..Sampling::LINUX
            },
        )
        .unwrap();
        adc.push(0, Ok(800_000));
        adc.push(0, failure);
        let result = sim.run(ctrl.monitor(&mut bus, &sim, &mut adc, &mut sensor, 20000));
        match failure {
            Ok(_) => assert_eq!(result, Err(Fault::Thermistor(Side::First).into())),
            Err(Kind::Gone) => assert_eq!(result, Err(Error::Gone)),
            Err(k) => assert_eq!(result, Err(Fault::Adc(k).into())),
        }
        assert_eq!(ctrl.protection(), (State::Blocked, Some(Cause::Monitor)));
        assert_eq!(sensor.reading(), None);
        inhibited(&mut bus);
    }
}
#[test]
fn cooling_vote_and_interrupted_cutoff() {
    let (sim, mut bus, mut ctrl, mut adc) = setup();
    page(&mut bus, BANK.typec)[VCONN as usize] |= 2;
    bus.target::<Page>(BANK.charger).unwrap().stuck = Some(CHG_ENABLE);
    assert!(
        sim.run(ctrl.protect(&mut bus, &sim, Cause::External))
            .is_err()
    );
    assert_eq!(ctrl.protection().0, State::Failed);
    assert_eq!(page(&mut bus, BANK.typec)[VCONN as usize] & 2, 0);
    assert_eq!(page(&mut bus, BANK.usb)[CMD_IL as usize] & 1, 1);
    bus.target::<Page>(BANK.charger).unwrap().stuck = None;
    let mut sensor = sensors();
    let mut vote = Cooling {
        controller: &mut ctrl,
        adc: &mut adc,
        sensors: &mut sensor,
    };
    sim.run(vote.cool(&mut bus, &sim, 1)).unwrap();
    assert_eq!(thermal::Cooling::<TargetBus>::current(&vote), 1);
    assert_eq!(
        sim.run(vote.cool(&mut bus, &sim, 2)),
        Err(Invalid::Range.into())
    );
    unplug(&mut bus);
    sim.run(vote.cool(&mut bus, &sim, 0)).unwrap();
    assert_eq!(thermal::Cooling::<TargetBus>::current(&vote), 0);
    inhibited(&mut bus);
}
fn drain() -> Discharge<usize, usize> {
    let d = analog::DISCHARGE;
    Discharge {
        line: Line {
            pin: 1,
            active_low: false,
        },
        vbus: 2,
        path: d.path,
        maximum_uv: d.maximum_uv,
        safe_uv: d.safe_uv,
        samples: d.samples,
        readback: d.readback,
        fall: d.fall,
    }
}
#[test]
fn discharge_requires_verified_conditions() {
    let (sim, mut bus, mut ctrl, mut adc) = setup();
    let mut io = pins();
    let mut d = drain();
    sim.run(ctrl.protect(&mut bus, &sim, Cause::External))
        .unwrap();
    assert_eq!(
        sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).start(&sim)),
        Err(Fault::Cooling.into())
    );
    assert_eq!(io.attempts.len(), 0);
    d.path = Path::Isolating;
    adc.level(2, 6_000_000).unwrap();
    assert_eq!(
        sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).start(&sim)),
        Err(Fault::Voltage(6_000_000).into())
    );
    assert_eq!(io.attempts.len(), 0);
    adc.level(2, 5_000_000).unwrap();
    assert!(matches!(
        sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).start(&sim)),
        Err(Error::Timeout {
            waiting_for: Wait::Bleed,
            ..
        })
    ));
    assert!(!io.levels()[1]);
    assert_eq!(ctrl.protection().0, State::Blocked);
    adc.push(2, Ok(5_000_000));
    adc.push(2, Ok(2_400_000));
    adc.push(2, Ok(350_000));
    sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).start(&sim))
        .unwrap();
    assert!(io.levels()[1]);
    io.inject(Injection::Failure(1, Kind::Device));
    assert_eq!(
        sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).stop(&sim)),
        Err(Fault::Gpio(Kind::Device).into())
    );
    assert_eq!(ctrl.protection().0, State::Discharging);
    unplug(&mut bus);
    assert_eq!(
        sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut sensors())),
        Err(Invalid::State.into())
    );
    sim.run(ctrl.discharge(&mut bus, &mut adc, &mut io, d).stop(&sim))
        .unwrap();
    assert!(!io.levels()[1]);
}
fn scan() -> Scan<usize> {
    let cfg = analog::SCAN;
    Scan {
        channel: 3,
        dry_uv: cfg.dry_uv,
        samples: cfg.samples,
        timing: cfg.timing,
    }
}
#[test]
fn leakage_both_pins_and_recheck() {
    let (sim, mut bus, mut ctrl, mut adc) = setup();
    sim.run(ctrl.protect(&mut bus, &sim, Cause::Water)).unwrap();
    assert!(
        sim.run(ctrl.moisture(&mut bus, &sim, &mut adc, scan()))
            .is_err()
    );
    unplug(&mut bus);
    page(&mut bus, BANK.typec)[CRUDE_SENSOR as usize] = 0xa3;
    adc.push(3, Ok(1_000_000));
    let m = sim
        .run(ctrl.moisture(&mut bus, &sim, &mut adc, scan()))
        .unwrap();
    assert_eq!((m.first, m.second), (1_000_000, None));
    assert_eq!(m.recheck, ctrl.recheck());
    assert_eq!(
        sim.run(ctrl.moisture(&mut bus, &sim, &mut adc, scan())),
        Err(Invalid::State.into())
    );
    assert_eq!(
        sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut sensors())),
        Err(Fault::Water.into())
    );
    sim.advance(s(60));
    adc.push(3, Ok(4_000_000));
    adc.push(3, Ok(2_800_000));
    let m = sim
        .run(ctrl.moisture(&mut bus, &sim, &mut adc, scan()))
        .unwrap();
    assert_eq!(m.second, Some(2_800_000));
    assert!(m.recheck.is_some());
    sim.advance(s(60));
    adc.push(3, Err(Kind::Timeout));
    assert_eq!(
        sim.run(ctrl.moisture(&mut bus, &sim, &mut adc, scan())),
        Err(Fault::Adc(Kind::Timeout).into())
    );
    assert_eq!(page(&mut bus, BANK.typec)[CRUDE_SENSOR as usize], 0xa3);
    assert_eq!(page(&mut bus, BANK.typec)[SBU_CFG as usize], 0);
    let dry = sim
        .run(ctrl.moisture(&mut bus, &sim, &mut adc, scan()))
        .unwrap();
    assert_eq!(dry.recheck, None);
    assert_eq!(dry.second, Some(4_100_000));
    inhibited(&mut bus);
    sim.run(ctrl.recover_connector(&mut bus, &sim, &mut adc, &mut sensors()))
        .unwrap();
}
fn cut(at: usize) -> usize {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = qcom_smb5_model::bus();
    analog::populate(&mut bus);
    let mut stack = sim.run(analog::prepare(&mut bus, &sim)).unwrap();
    page(&mut bus, BANK.typec)[CRUDE_SENSOR as usize] = 0x83;
    let count = Cell::new(0);
    let mut bus = transport::Cut {
        bus,
        count: &count,
        at,
    };
    let mut ready = false;
    {
        let mut f = pin!(stack.exercise(&mut bus, &sim));
        for _ in 0..1000 {
            if let core::task::Poll::Ready(result) = step(f.as_mut()) {
                result.unwrap();
                ready = true;
                break;
            }
            if count.get() == at {
                break;
            }
            sim.advance(ms(1));
        }
    }
    let transfers = count.get();
    assert_eq!(ready, at == usize::MAX);
    if !ready {
        assert_eq!(transfers, at);
        if stack.ctrl.protection().0 == State::Discharging {
            sim.run(
                stack
                    .ctrl
                    .discharge(&mut bus, &mut stack.adc, &mut stack.gpio, analog::DISCHARGE)
                    .stop(&sim),
            )
            .unwrap();
        }
        sim.run(stack.adc.start(&mut bus, &sim)).unwrap();
        sim.run(stack.ctrl.protect(&mut bus, &sim, Cause::Water))
            .unwrap();
        sim.run(
            stack
                .ctrl
                .moisture(&mut bus, &sim, &mut stack.adc, analog::SCAN),
        )
        .unwrap();
        sim.run(stack.ctrl.recover_connector(
            &mut bus,
            &sim,
            &mut stack.adc,
            &mut analog::monitor(),
        ))
        .unwrap();
    }
    inhibited(&mut bus.bus);
    assert_eq!(stack.ctrl.protection(), (State::Clear, None));
    assert_eq!(page(&mut bus.bus, BANK.typec)[CRUDE_SENSOR as usize], 0x83);
    assert_eq!(page(&mut bus.bus, BANK.typec)[SBU_CFG as usize], 0);
    assert_eq!(
        bus.bus
            .target::<qpnp_model::Page>(analog::PAGES[1])
            .unwrap()
            .reg(0x10),
        0
    );
    transfers
}
#[test]
fn cancellation_across_adc_and_discharge() {
    let transfers = cut(usize::MAX);
    println!("analog paths {transfers} transfers");
    for at in 1..=transfers {
        cut(at);
    }
}
#[test]
fn futures() {
    let sim = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = qcom_smb5_model::bus();
    analog::populate(&mut bus);
    let mut stack = sim.run(analog::prepare(&mut bus, &sim)).unwrap();
    let sim = hw::NopHal::new();
    let mut bus = qcom_spmi::Controller::new(
        qcom_spmi_model::windows(&hw::testing::ZeroMmio),
        qcom_spmi::Config::HOLI,
    );
    let mut probe = analog::monitor();
    {
        let f = stack.ctrl.regulate(&mut bus, &sim, profile::PLAN);
        hw::testing::assert_send(&f);
        println!("zone {}", size_of_val(&f));
    }
    {
        let f = stack
            .ctrl
            .monitor(&mut bus, &sim, &mut stack.adc, &mut probe, 25000);
        hw::testing::assert_send(&f);
        println!("temperature {}", size_of_val(&f));
    }
    {
        let f = stack
            .ctrl
            .moisture(&mut bus, &sim, &mut stack.adc, analog::SCAN);
        hw::testing::assert_send(&f);
        println!("SBU {}", size_of_val(&f));
    }
    {
        let mut d =
            stack
                .ctrl
                .discharge(&mut bus, &mut stack.adc, &mut stack.gpio, analog::DISCHARGE);
        let f = d.start(&sim);
        hw::testing::assert_send(&f);
        println!("discharge {}", size_of_val(&f));
    }
}
