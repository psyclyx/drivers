//! Published source settings, external control and alarm handling.
use charger::{Cycle, Envelope, Input, Limits, Phase, Point, Pump, Ratio};
use gpio::{Input as _, Output};
use hw::time::ms;
use i2c_model::{Indexed, SimI2c};
use ln8411::{
    Controller, Error, Invalid, Source, State,
    adapter::{Converter, Die, Ramp, Reverse, preset},
    regs::INT_MASK,
};
use ln8411_model::{CONFIG, ModelConfig, Pump as Device};
use sim::{DMA_BASE, FlatRegs, Sim};
use thermal::Zones;

const USB: Envelope = Envelope {
    input: Input::Usb,
    min_uv: 3_300_000,
    step_uv: 20_000,
    step_ua: 50_000,
    limits: Limits {
        max_uv: 18_000_000,
        max_ua: 3_000_000,
        max_uw: 28_000_000,
    },
};
const CYCLE: Cycle = Cycle {
    ratio: Ratio::Two,
    float_uv: 4_350_000,
    input_ua: 2_000_000,
    topoff_ua: 500_000,
    pack_uv: 4_000_000,
};
fn setup(inserted: Option<Source>) -> (Sim<FlatRegs>, SimI2c, Controller) {
    let cfg = ModelConfig {
        inserted,
        ..ModelConfig::default()
    };
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(Device::new(cfg).bus()),
        Controller::new(CONFIG).unwrap(),
    )
}
fn device(bus: &mut SimI2c) -> &mut Device {
    &mut bus
        .bus
        .target_mut::<Indexed<Device>>(CONFIG.addr)
        .unwrap()
        .device
}
#[test]
fn caps_and_bad_grids_rejected_before_io() {
    let (h, mut b, mut c) = setup(Some(Source::Usb));
    let mut converter = Converter {
        controller: &mut c,
        ramp: None,
    };
    for bad in [
        Envelope {
            step_uv: 40_000,
            ..USB
        },
        Envelope { step_ua: 0, ..USB },
        Envelope {
            step_ua: 30_000,
            ..USB
        },
    ] {
        assert_eq!(
            h.run(converter.prepare(&mut b, &h, bad, CYCLE)),
            Err(Error::Invalid(Invalid::Supply))
        );
    }
    let cycle = Cycle {
        pack_uv: 2_990_000,
        ..CYCLE
    };
    assert!(h.run(converter.prepare(&mut b, &h, USB, cycle)).is_err());
    h.run(converter.stop(&mut b, &h)).unwrap();
    assert_eq!(device(&mut b).writes.len(), 0);
    assert_eq!(converter.controller.state(), State::Attached);
    assert_eq!(
        preset(USB, CYCLE).unwrap(),
        Point {
            uv: 8_500_000,
            ua: 2_200_000
        }
    );
}
#[test]
fn wired_confirmation_and_recovery() {
    let (h, mut b, mut c) = setup(Some(Source::Usb));
    let mut converter = Converter {
        controller: &mut c,
        ramp: None,
    };
    let mut point = h.run(converter.prepare(&mut b, &h, USB, CYCLE)).unwrap();
    point.ua -= 50_000;
    assert_eq!(
        h.run(converter.enable(&mut b, &h, point)),
        Err(Error::Invalid(Invalid::Contract))
    );
    assert_eq!(converter.controller.state(), State::Failed);
    assert_eq!(converter.controller.cached_temperature(Die), None);
    h.run(converter.stop(&mut b, &h)).unwrap();
    let agreed = h.run(converter.prepare(&mut b, &h, USB, CYCLE)).unwrap();
    h.run(converter.enable(&mut b, &h, agreed)).unwrap();
    assert_eq!(converter.controller.cached_temperature(Die), Some(33_000));
    assert_eq!(
        h.run(converter.controller.drive(&mut b, &h, Reverse, true)),
        Err(Error::Invalid(Invalid::State))
    );
    assert_eq!(
        h.run(converter.controller.drive(&mut b, &h, Reverse, false)),
        Err(Error::Invalid(Invalid::State))
    );
    let step = h.run(converter.step(&mut b, &h, agreed)).unwrap();
    assert_eq!(step.phase, Phase::Current);
    assert_eq!(h.run(converter.reduce(&mut b, &h, step.point)), Ok(None));
    converter.controller.invalidate();
    assert_eq!(converter.controller.cached_temperature(Die), None);
    h.run(converter.stop(&mut b, &h)).unwrap();
}
#[test]
fn wireless_rollback_tracks_pack_and_receiver_resolution() {
    let (h, mut b, mut c) = setup(Some(Source::Wireless));
    let source = Envelope {
        input: Input::Wireless,
        step_uv: 10_000,
        step_ua: 1000,
        ..USB
    };
    let cycle = Cycle {
        ratio: Ratio::Four,
        ..CYCLE
    };
    let mut converter = Converter {
        controller: &mut c,
        ramp: Some(Ramp {
            floor_uv: 16_400_000,
            after: ms(300),
        }),
    };
    let initial = h.run(converter.prepare(&mut b, &h, source, cycle)).unwrap();
    assert_eq!(
        initial,
        Point {
            uv: 16_480_000,
            ua: 1_699_000
        }
    );
    assert!(source.allows(initial));
    device(&mut b).channels([1000, 2637, 0, 2637, 0, 3200, 0, 0, 34]);
    h.run(converter.enable(&mut b, &h, initial)).unwrap();
    let mut point = initial;
    for uv in [16_440_000, 16_400_000] {
        let decrease = h.run(converter.reduce(&mut b, &h, point)).unwrap().unwrap();
        assert_eq!(decrease.after, ms(300));
        point = decrease.point;
        assert_eq!(point.uv, uv);
        assert_eq!(point.ua, initial.ua);
        assert!(source.allows(point));
        h.advance(decrease.after);
    }
    assert_eq!(h.run(converter.reduce(&mut b, &h, point)), Ok(None));
    h.run(converter.stop(&mut b, &h)).unwrap();
    assert_eq!(converter.controller.state(), State::Stopped);
}
#[test]
fn insertion_irq_mask_and_read_to_clear() {
    let (h, mut b, mut c) = setup(None);
    h.run(c.start(&mut b, &h)).unwrap();
    device(&mut b).reg[INT_MASK as usize] = 0x80;
    h.run(c.insertion_irq(&mut b, &h, false)).unwrap();
    device(&mut b).insert(Some(Source::Wireless));
    assert!(!b.bus.irq_asserted(CONFIG.addr));
    assert_eq!(device(&mut b).get(INT_MASK), 0x8b);
    h.run(c.insertion_irq(&mut b, &h, true)).unwrap();
    assert!(b.bus.irq_asserted(CONFIG.addr));
    assert_eq!(h.run(c.events(&mut b, &h)).unwrap().insertion, 2);
    assert!(!b.bus.irq_asserted(CONFIG.addr));
    device(&mut b).insert(Some(Source::Usb));
    assert_eq!(h.run(c.events(&mut b, &h)).unwrap().insertion, 3);
}
#[test]
fn reverse_supply_gpio_tracks_live_converter() {
    let (h, mut b, mut c) = setup(None);
    h.run(c.drive(&mut b, &h, Reverse, true)).unwrap();
    assert_eq!(h.run(c.sense(&mut b, &h, Reverse)), Ok(true));
    h.run(c.drive(&mut b, &h, Reverse, true)).unwrap();
    h.run(c.drive(&mut b, &h, Reverse, false)).unwrap();
    assert_eq!(h.run(c.sense(&mut b, &h, Reverse)), Ok(false));
    h.run(c.drive(&mut b, &h, Reverse, false)).unwrap();
    assert_eq!(c.state(), State::Idle);
    assert_eq!(c.cached_temperature(Die), None);
}
#[test]
fn adapter_futures() {
    let h = hw::NopHal::new();
    let mut b =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut c = Controller::new(CONFIG).unwrap();
    let mut converter = Converter {
        controller: &mut c,
        ramp: None,
    };
    {
        let f = converter.prepare(&mut b, &h, USB, CYCLE);
        hw::testing::assert_send(&f);
        println!("pump prepare {}", size_of_val(&f));
    }
    {
        let f = converter.reduce(&mut b, &h, preset(USB, CYCLE).unwrap());
        hw::testing::assert_send(&f);
        println!("reduce {}", size_of_val(&f));
    }
    {
        let f = c.drive(&mut b, &h, Reverse, true);
        hw::testing::assert_send(&f);
        println!("reverse GPIO {}", size_of_val(&f));
    }
}

#[test]
fn interrupted_reverse_line_can_be_returned_to_standby() {
    let (sim, mut bus, mut ctrl) = setup(None);
    assert_eq!(
        sim.run_within(hw::time::ms(10), ctrl.drive(&mut bus, &sim, Reverse, true)),
        None
    );
    sim.run(ctrl.drive(&mut bus, &sim, Reverse, false)).unwrap();
    assert_eq!(ctrl.state(), State::Idle);
    sim.run(ctrl.drive(&mut bus, &sim, Reverse, true)).unwrap();
    let cut = CONFIG.timeouts.disable + CONFIG.timeouts.reset + hw::time::ms(10);
    assert_eq!(
        sim.run_within(cut, ctrl.drive(&mut bus, &sim, Reverse, false)),
        None
    );
    sim.run(ctrl.drive(&mut bus, &sim, Reverse, false)).unwrap();
    assert_eq!(ctrl.state(), State::Idle);
    assert_eq!(sim.run(ctrl.sense(&mut bus, &sim, Reverse)), Ok(false));
}
