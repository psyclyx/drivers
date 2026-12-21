//! Shared minimum voltage, ramp cancellation and selector readback.
use hw::time::us;
use i2c_model::SimI2c;
use regulator::{Level, Manager};
use s2mpg14::{
    Chip::{S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Error, Fault, Invalid, Mode, Rail,
    bank::PM,
    supply::{Levels, Power, Switch, Voltage},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

const RAIL: Rail = Rail::Ldo(7);
const MINIMUM: Voltage = Voltage {
    min_uv: 2_010_000,
    max_uv: 3_350_000,
    rate: Some(1000),
};
const HIGH: Voltage = Voltage {
    min_uv: 3_045_000,
    ..MINIMUM
};
const TABLE: [Voltage; 2] = [MINIMUM, HIGH];

fn provider(requests: &[Voltage]) -> s2mpg14::Result<Levels<'_>> {
    Levels::new(Switch::new(Main, RAIL, Mode::Normal)?, requests)
}

#[test]
fn requests_are_validated_before_io() {
    for table in [
        &[][..],
        &[HIGH, MINIMUM],
        &[MINIMUM, MINIMUM],
        &[Voltage {
            rate: Some(0),
            ..MINIMUM
        }],
        &[Voltage {
            max_uv: MINIMUM.min_uv,
            ..MINIMUM
        }],
    ] {
        assert!(matches!(
            provider(table),
            Err(Error::Invalid(Invalid::Voltage))
        ));
    }
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut levels = provider(&TABLE).unwrap();
    assert_eq!(levels.rail(), RAIL);
    assert_eq!(levels.requests(), TABLE);
    for (chip, level, invalid) in [(Main, 3, Invalid::Level(3)), (Sub, 1, Invalid::Rail)] {
        let mut b = SimI2c::new(bus(chip));
        let mut pmic = Controller::new(config(chip));
        h.run(pmic.start(&mut b, &h)).unwrap();
        let before = b.transfers;
        assert_eq!(
            h.run(levels.level(
                &mut Power {
                    pmic: &mut pmic,
                    bus: &mut b
                },
                &h,
                level
            )),
            Err(invalid.into())
        );
        assert_eq!(b.transfers, before);
    }
}

#[test]
fn minimum_and_maximum_of_each_rail() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for chip in [Main, Sub] {
        let mut b = SimI2c::new(bus(chip));
        let mut pmic = Controller::new(config(chip));
        h.run(pmic.start(&mut b, &h)).unwrap();
        let mut power = Power {
            pmic: &mut pmic,
            bus: &mut b,
        };
        for desc in chip.rails() {
            let lo = desc.range.min_uv;
            let hi = desc.range.list(desc.range.max_sel).unwrap();
            let table = [lo, hi].map(|uv| Voltage {
                min_uv: uv,
                max_uv: uv,
                rate: None,
            });
            let rail = Switch::new(chip, desc.rail, Mode::Normal).unwrap();
            let mut levels = Levels::new(rail, &table).unwrap();
            for (level, target) in [(1, lo), (2, hi), (1, lo), (0, lo)] {
                let old = bank(&mut power.bus.bus, PM).reg;
                h.run(levels.level(&mut power, &h, level)).unwrap();
                let mut updated = bank(&mut power.bus.bus, PM).reg;
                let mode = if level == 0 { Mode::Off } else { Mode::Normal };
                assert_eq!(h.run(power.pmic.mode(power.bus, &h, desc.rail)), Ok(mode));
                assert_eq!(
                    h.run(power.pmic.voltage(power.bus, &h, desc.rail))
                        .unwrap()
                        .uv,
                    target
                );
                for (r, mask) in [
                    (desc.selector, desc.range.max_sel as u8),
                    (desc.control, desc.mask),
                ] {
                    let i = usize::from(r);
                    updated[i] = (updated[i] & !mask) | (old[i] & mask);
                }
                assert_eq!(updated, old);
            }
        }
    }
}

#[test]
fn cancelled_ramp_is_settled_before_restoring_shared_voltage() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Main));
    let mut pmic = Controller::new(config(Main));
    h.run(pmic.start(&mut b, &h)).unwrap();
    let mut power = Power {
        pmic: &mut pmic,
        bus: &mut b,
    };
    let mut levels = provider(&TABLE).unwrap();
    let mut votes = Manager::<2>::new();
    h.run(votes.port(&mut levels, 0).unwrap().level(&mut power, &h, 1))
        .unwrap();
    assert!(
        h.run_within(
            us(50),
            votes.port(&mut levels, 1).unwrap().level(&mut power, &h, 2)
        )
        .is_none()
    );
    assert_eq!(votes.demand(), 1);
    assert!(votes.pending() && levels.pending_settle());
    assert_eq!(
        h.run(power.pmic.voltage(power.bus, &h, RAIL)).unwrap().uv,
        3_050_000
    );
    let before = h.now();
    h.run(votes.recover(&mut levels, &mut power, &h)).unwrap();
    // Finish the remaining rise, then wait for the full rollback and enable.
    assert_eq!(h.now().since(before), us(1025 - 50 + 1025 + 128));
    assert!(!votes.pending() && !levels.pending_settle());
    assert_eq!(
        h.run(power.pmic.voltage(power.bus, &h, RAIL)).unwrap().uv,
        2_025_000
    );
    for (owner, level, demand) in [(1, 2, 2), (1, 0, 1), (0, 0, 0)] {
        h.run(
            votes
                .port(&mut levels, owner)
                .unwrap()
                .level(&mut power, &h, level),
        )
        .unwrap();
        assert_eq!(votes.demand(), demand);
    }
    assert_eq!(h.run(power.pmic.mode(power.bus, &h, RAIL)), Ok(Mode::Off));
}

#[test]
fn failed_readback_never_commits() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Main));
    let mut pmic = Controller::new(config(Main));
    h.run(pmic.start(&mut b, &h)).unwrap();
    let mut power = Power {
        pmic: &mut pmic,
        bus: &mut b,
    };
    let mut levels = provider(&TABLE).unwrap();
    let desc = Main.descriptor(RAIL).unwrap();
    bank(&mut power.bus.bus, PM).ignore = Some(desc.selector);
    assert_eq!(
        h.run(levels.level(&mut power, &h, 1)),
        Err(Fault::Readback(desc.selector).into())
    );
    assert_eq!(h.run(power.pmic.mode(power.bus, &h, RAIL)), Ok(Mode::Off));
    h.run(levels.level(&mut power, &h, 1)).unwrap();
    bank(&mut power.bus.bus, PM).ignore = Some(desc.control);
    assert_eq!(
        h.run(levels.level(&mut power, &h, 0)),
        Err(Fault::Readback(desc.control).into())
    );
    power.bus.vanish();
    assert_eq!(h.run(levels.level(&mut power, &h, 0)), Err(Error::Gone));
}

#[test]
fn direct_repeat_cannot_skip_an_active_voltage_ramp() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Main));
    let mut p = Controller::new(config(Main));
    h.run(p.start(&mut b, &h)).unwrap();
    h.run(p.set_voltage(&mut b, &h, RAIL, MINIMUM)).unwrap();
    let start = h.now();
    for _ in 0..4 {
        assert!(
            h.run_within(us(100), p.set_voltage(&mut b, &h, RAIL, HIGH))
                .is_none()
        );
        assert_eq!(h.run(p.voltage(&mut b, &h, RAIL)).unwrap().uv, 3_050_000);
    }
    h.run(p.set_voltage(&mut b, &h, RAIL, HIGH)).unwrap();
    assert_eq!(h.now().since(start), us(1025));
}

#[test]
fn lost_voltage_reply_cannot_turn_an_enable_into_an_early_success() {
    use core::pin::pin;
    use hw::exec::step;
    use i2c_model::PauseAfter;
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Main));
    let mut p = Controller::new(config(Main));
    h.run(p.start(&mut b, &h)).unwrap();
    h.run(p.set_voltage(&mut b, &h, RAIL, MINIMUM)).unwrap();
    let mut stalled = PauseAfter::new(&mut b, 2);
    assert!(step(pin!(p.set_voltage(&mut stalled, &h, RAIL, HIGH))).is_pending());
    assert_eq!(h.run(p.voltage(&mut b, &h, RAIL)).unwrap().uv, 3_050_000);
    h.advance(us(2100));
    let start = h.now();
    h.run(p.set_mode(&mut b, &h, RAIL, Mode::Normal)).unwrap();
    assert_eq!(h.now().since(start), us(1025 + 128));
}

#[test]
fn interrupted_enable_holds_other_rail_writes_and_shutdown() {
    use core::pin::pin;
    use hw::exec::step;
    use i2c_model::PauseAfter;
    for chip in [Main, Sub] {
        let rail = Rail::Buck(2);
        let other = Rail::Ldo(1);
        let h = Sim::new(FlatRegs::new(0), DMA_BASE);
        let mut b = SimI2c::new(bus(chip));
        let mut p = Controller::new(config(chip));
        h.run(p.start(&mut b, &h)).unwrap();
        let mut stalled = PauseAfter::new(&mut b, 1);
        assert!(step(pin!(p.set_mode(&mut stalled, &h, rail, Mode::Normal))).is_pending());
        assert!(p.pending_settle());
        let n = b.transfers;
        let start = h.now();
        assert!(
            h.run_within(us(48), p.set_mode(&mut b, &h, other, Mode::Normal))
                .is_none()
        );
        assert!(h.run_within(us(48), p.stop(&mut b, &h)).is_none());
        assert_eq!(n, b.transfers);
        assert!(p.pending_settle());
        h.run(p.stop(&mut b, &h)).unwrap();
        assert_eq!(
            h.now().since(start),
            chip.descriptor(rail).unwrap().settle()
        );
        assert!(!p.pending_settle());
        h.run(p.start(&mut b, &h)).unwrap();
        assert_eq!(h.run(p.mode(&mut b, &h, rail)), Ok(Mode::Normal));
    }
}
