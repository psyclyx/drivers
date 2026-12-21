//! CE gating and dynamic grants with fault and cancellation coverage.
use bq25600::{
    Controller, Error, Fault, Invalid, State,
    parallel::{Parallel, plan},
    wire,
};
use bq25600_model::{CONFIG, Charger, Fault as Inject};
use charger::{
    Load, Point,
    secondary::{Bus, Device, Feed, Grant, Role, Supply},
};
use core::pin::pin;
use gpio::Line;
use gpio_model::{Injection, Model, ModelConfig};
use hw::{Kind, exec::step, time::ms};
use i2c_model::{SimI2c, TargetBus};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const MAIN: Load = Load {
    input_ua: 500_000,
    charge_ua: 1_200_000,
    float_uv: 4_100_000,
};
fn grant(uv: u32, input_ua: u32, charge_ua: u32) -> Grant {
    let total = Load {
        input_ua: MAIN.input_ua + input_ua,
        charge_ua: MAIN.charge_ua + charge_ua,
        float_uv: 4_200_000,
    };
    Grant::split(
        Role::Parallel,
        Feed {
            supply: Supply::Usb,
            point: Point {
                uv,
                ua: total.input_ua,
            },
        },
        total,
        MAIN,
    )
    .unwrap()
}
fn live() -> Grant {
    grant(5_000_000, 987_654, 759_999)
}
fn pins() -> Model<1> {
    Model::new(ModelConfig {
        levels: [true],
        delay: ms(1),
    })
}
fn path<'a>(c: &'a mut Controller, p: &'a mut Model<1>) -> Parallel<'a, usize, Model<1>> {
    Parallel {
        controller: c,
        maximum: CONFIG.profile,
        pins: p,
        ce: Line {
            pin: 0,
            active_low: true,
        },
        readback: Some(ms(1)),
    }
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Controller, Model<1>) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(CONFIG.addr, Charger::default())),
        Controller::new(CONFIG).unwrap(),
        pins(),
    )
}
fn hw(b: &mut SimI2c) -> &mut Charger {
    b.bus.target_mut(CONFIG.addr).unwrap()
}
#[test]
fn budgeted_active_low_enable_and_disable() {
    let (h, mut b, mut c, mut bank) = setup();
    let mut p = path(&mut c, &mut bank);
    let mut bus = Bus {
        control: &mut (),
        device: &mut b,
    };
    let (profile, limit) = plan(CONFIG.profile, live()).unwrap();
    assert_eq!(
        limit,
        Load {
            input_ua: 900_000,
            charge_ua: 720_000,
            float_uv: 4_176_000
        }
    );
    assert_eq!(profile.battery_mv, 4176);
    h.run(p.prepare(&mut bus, &h, live())).unwrap();
    assert!(!hw(bus.device).enabled());
    assert_eq!(p.pins.levels(), &[true]);
    assert_eq!(hw(bus.device).reg[0] & 31, 8);
    assert_eq!(hw(bus.device).reg[2] & 63, 12);
    assert!(
        h.run(p.enable(&mut bus, &h, grant(5_000_000, 987_654, 760_000)))
            .is_err()
    );
    h.run(p.enable(&mut bus, &h, live())).unwrap();
    assert_eq!(p.pins.levels(), &[false]);
    assert!(hw(bus.device).enabled());
    h.run(p.check(&mut bus, &h, live())).unwrap();
    assert_eq!(hw(bus.device).kicks, 2);
    h.run(p.stop(&mut bus, &h)).unwrap();
    assert!(!hw(bus.device).enabled());
    assert_eq!(p.pins.levels(), &[true]);
    let drives: Vec<_> = p.pins.attempts.iter().filter_map(|a| a.drive).collect();
    assert_eq!(drives, [true, false, true]);
}
#[test]
fn parallel_uses_fitted_voltage_and_rechecks_source_detection_before_ce() {
    let variant = bq25600::Variant::Bq25601D;
    for changed in [false, true] {
        let (h, mut b, _, mut bank) = setup();
        hw(&mut b).reg[wire::PART as usize] = 2 << 3;
        let mut c = Controller::with_variant(CONFIG, variant).unwrap();
        let mut p = path(&mut c, &mut bank);
        let mut bus = Bus {
            control: &mut (),
            device: &mut b,
        };
        let (_, limit) = bq25600::parallel::plan_for(variant, CONFIG.profile, live()).unwrap();
        assert_eq!(limit.float_uv, 4_199_000);
        assert_eq!(
            <Parallel<'_, _, _> as Device<(), SimI2c>>::plan(&p, live()),
            Ok(limit)
        );
        h.run(p.prepare(&mut bus, &h, live())).unwrap();
        assert_eq!(hw(bus.device).reg[wire::VOLTAGE as usize] >> 3, 11);
        if changed {
            let ic = hw(bus.device);
            ic.reg[wire::STATUS as usize] &= !4;
            ic.inject(Inject::Source(23));
            let error = h.run(p.enable(&mut bus, &h, live())).unwrap_err();
            assert_eq!(error, Error::Device(Fault::Mismatch(wire::INPUT)));
            assert!(!p.pins.attempts.iter().any(|a| a.drive == Some(false)));
        } else {
            h.run(p.enable(&mut bus, &h, live())).unwrap();
            assert_eq!(p.pins.levels(), &[false]);
            h.run(p.check(&mut bus, &h, live())).unwrap();
            h.run(p.stop(&mut bus, &h)).unwrap();
        }
        assert_eq!(p.pins.levels(), &[true]);
        assert_eq!(p.controller.state(), State::Stopped);
        assert!(!hw(bus.device).enabled());
    }
}
#[test]
fn preflight_and_live_faults() {
    for failure in 0..6 {
        let (h, mut b, mut c, mut bank) = setup();
        let mut p = path(&mut c, &mut bank);
        let mut bus = Bus {
            control: &mut (),
            device: &mut b,
        };
        h.run(p.prepare(&mut bus, &h, live())).unwrap();
        if failure == 0 {
            hw(bus.device).reg[wire::STATUS as usize] = 0;
        } else if failure == 1 {
            p.pins.inject(Injection::Failure(0, Kind::Device));
        }
        let start = h.run(p.enable(&mut bus, &h, live()));
        if failure < 2 {
            assert!(start.is_err());
            if failure == 0 {
                assert!(!p.pins.attempts.iter().any(|a| a.drive == Some(false)));
            }
        } else {
            start.unwrap();
            match failure {
                2 => p.pins.inject(Injection::Input(0, true)),
                3 => hw(bus.device).alarm(128, 0),
                4 => hw(bus.device).reg[wire::CURRENT as usize] ^= 1,
                _ => hw(bus.device).inject(Inject::Reject(wire::POWER)),
            }
            assert!(h.run(p.check(&mut bus, &h, live())).is_err());
        }
        assert_eq!(p.pins.levels(), &[true]);
        assert_eq!(p.controller.state(), State::Stopped);
        assert!(!hw(bus.device).enabled());
    }
}
#[test]
fn power_lost_during_cutoff_still_revokes_local_permission() {
    let (h, mut b, mut c, mut bank) = setup();
    let mut bus = Bus {
        control: &mut (),
        device: &mut b,
    };
    let mut p = path(&mut c, &mut bank);
    h.run(p.prepare(&mut bus, &h, live())).unwrap();
    h.run(p.enable(&mut bus, &h, live())).unwrap();
    p.pins.vanish();
    assert_eq!(h.run(p.stop(&mut bus, &h)), Err(Error::Gone));
    assert!(!hw(bus.device).enabled());
}
#[test]
fn interrupted_pin_switch() {
    for cut in 0..3 {
        let (h, mut b, mut c, mut bank) = setup();
        let mut bus = Bus {
            control: &mut (),
            device: &mut b,
        };
        let mut p = path(&mut c, &mut bank);
        h.run(p.prepare(&mut bus, &h, live())).unwrap();
        {
            let mut future = pin!(p.enable(&mut bus, &h, live()));
            for _ in 0..=cut {
                assert!(step(future.as_mut()).is_pending());
                h.advance(ms(1));
            }
        }
        assert!(hw(bus.device).enabled());
        h.run(p.stop(&mut bus, &h)).unwrap();
        assert_eq!(p.pins.levels(), &[true]);
        assert!(!hw(bus.device).enabled());
    }
}
#[test]
fn no_io_on_bad_limits_and_deassert_failure() {
    let (h, mut b, mut c, mut bank) = setup();
    let mut bus = Bus {
        control: &mut (),
        device: &mut b,
    };
    let mut p = path(&mut c, &mut bank);
    for bad in [
        grant(4_400_000, 500_000, 700_000),
        grant(6_500_000, 500_000, 700_000),
        grant(5_000_000, 99_999, 700_000),
        grant(5_000_000, 500_000, 59_999),
    ] {
        assert_eq!(
            h.run(p.prepare(&mut bus, &h, bad)),
            Err(Error::Invalid(Invalid::Profile))
        );
    }
    assert_eq!(p.pins.attempts, []);
    p.pins.inject(Injection::Failure(0, Kind::Timeout));
    assert_eq!(
        h.run(p.prepare(&mut bus, &h, live())),
        Err(Error::Device(Fault::Gpio(Kind::Timeout)))
    );
    assert_eq!(hw(bus.device).writes, []);
}
#[test]
fn futures() {
    let hal = hw::NopHal::new();
    let mut c = Controller::new(CONFIG).unwrap();
    let mut bank = pins();
    let mut p = path(&mut c, &mut bank);
    let cfg = qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000);
    let mut dev = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        cfg,
    )
    .unwrap();
    let mut bus = Bus {
        control: &mut (),
        device: &mut dev,
    };
    {
        let f = p.prepare(&mut bus, &hal, live());
        hw::testing::assert_send(&f);
        println!("prepare {}", size_of_val(&f));
    }
    {
        let f = p.enable(&mut bus, &hal, live());
        hw::testing::assert_send(&f);
        println!("CE enable {}", size_of_val(&f));
    }
    {
        let f = p.check(&mut bus, &hal, live());
        hw::testing::assert_send(&f);
        println!("monitor {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn profile_floor(input in 1u32..3_500_000,charge in 1u32..3_500_000,uv in 4_100_000u32..7_000_000){
        let g=grant(uv,input,charge);
        let actual=plan(CONFIG.profile,g);
        prop_assert_eq!(actual.is_ok(),input>=100_000&&charge>=60_000&&uv>4_400_000&&uv<6_500_000);
        if let Ok((profile,l))=actual{
            prop_assert!(g.allows(l));
            prop_assert_eq!(l.input_ua,input.min(1_200_000)/100_000*100_000);
            prop_assert_eq!(l.charge_ua,charge.min(900_000)/60_000*60_000);
            prop_assert!(profile.precharge_ma<=profile.charge_ma);
        }
    }
}
