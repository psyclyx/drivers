//! Preset voltage, shared ownership, interrupted updates and removal.
use hw::time::us;
use i2c_model::SimI2c;
use regulator::{Level, Manager};
use s2mpg14::{
    Chip::{S2mpg14 as Main, S2mpg15 as Sub},
    Controller, Error, Invalid, Mode, Rail,
    bank::PM,
    supply::{Power, Switch},
};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn matches_controller_before_io() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Sub));
    let mut p = Controller::new(config(Sub));
    h.run(p.start(&mut b, &h)).unwrap();
    let before = b.transfers;
    let mut power = Power {
        pmic: &mut p,
        bus: &mut b,
    };
    assert!(Switch::new(Main, Rail::Boost, Mode::Normal).is_err());
    assert!(Switch::new(Sub, Rail::BuckA, Mode::Off).is_err());
    let mut rail = Switch::new(Main, Rail::Buck(1), Mode::Normal).unwrap();
    assert_eq!(
        h.run(rail.level(&mut power, &h, 1)),
        Err(Invalid::Rail.into())
    );
    let mut rail = Switch::new(Sub, Rail::Buck(1), Mode::Normal).unwrap();
    assert_eq!(
        h.run(rail.level(&mut power, &h, 2)),
        Err(Invalid::Level(2).into())
    );
    assert_eq!(power.bus.transfers, before);
    power.bus.vanish();
    assert_eq!(h.run(rail.level(&mut power, &h, 1)), Err(Error::Gone));
}
#[test]
fn every_rail_retains_voltage() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    for chip in [Main, Sub] {
        let mut b = SimI2c::new(bus(chip));
        let mut p = Controller::new(config(chip));
        h.run(p.start(&mut b, &h)).unwrap();
        let mut power = Power {
            pmic: &mut p,
            bus: &mut b,
        };
        for d in chip.rails() {
            let mut original = bank(&mut power.bus.bus, PM).reg;
            original[d.selector as usize] = 0x5a;
            original[d.control as usize] &= !d.mask;
            bank(&mut power.bus.bus, PM).reg = original;
            for mode in [Mode::Standby, Mode::Mif, Mode::Normal] {
                let result = Switch::new(chip, d.rail, mode);
                let Some(bits) = d.encode(mode) else {
                    assert!(result.is_err());
                    continue;
                };
                let mut rail = result.unwrap();
                assert_eq!(rail.rail(), d.rail);
                let start = h.now();
                h.run(rail.level(&mut power, &h, 1)).unwrap();
                assert!(h.now().since(start) >= d.settle());
                let mut expected = original;
                expected[d.control as usize] |= bits;
                assert_eq!(bank(&mut power.bus.bus, PM).reg, expected);
                h.run(rail.level(&mut power, &h, 0)).unwrap();
                assert_eq!(bank(&mut power.bus.bus, PM).reg, original);
            }
        }
    }
}
#[test]
fn shared_settle_recovery() {
    let h = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut b = SimI2c::new(bus(Sub));
    let mut p = Controller::new(config(Sub));
    h.run(p.start(&mut b, &h)).unwrap();
    let mut power = Power {
        pmic: &mut p,
        bus: &mut b,
    };
    let mut rail = Switch::new(Sub, Rail::Buck(2), Mode::Normal).unwrap();
    let mut share = Manager::<2>::new();
    let begun = h.now();
    assert!(
        h.run_within(
            us(64),
            share.port(&mut rail, 0).unwrap().level(&mut power, &h, 1)
        )
        .is_none()
    );
    assert!(share.pending());
    assert_eq!(
        h.run(power.pmic.mode(power.bus, &h, rail.rail())),
        Ok(Mode::Normal)
    );
    h.run(share.recover(&mut rail, &mut power, &h)).unwrap();
    assert_eq!(
        h.now().since(begun),
        Sub.descriptor(rail.rail()).unwrap().settle()
    );
    assert_eq!(
        h.run(power.pmic.mode(power.bus, &h, rail.rail())),
        Ok(Mode::Off)
    );
    h.run(share.port(&mut rail, 0).unwrap().level(&mut power, &h, 1))
        .unwrap();
    let at = power.bus.transfers;
    h.run(share.port(&mut rail, 1).unwrap().level(&mut power, &h, 1))
        .unwrap();
    h.run(share.port(&mut rail, 0).unwrap().level(&mut power, &h, 0))
        .unwrap();
    assert_eq!(power.bus.transfers, at);
    let field = Sub.descriptor(rail.rail()).unwrap().control;
    bank(&mut power.bus.bus, PM).refuse = Some(field);
    assert!(
        h.run(share.port(&mut rail, 1).unwrap().level(&mut power, &h, 0))
            .is_err()
    );
    assert_eq!(share.demand(), 1);
    h.run(share.recover(&mut rail, &mut power, &h)).unwrap();
    h.run(share.port(&mut rail, 1).unwrap().level(&mut power, &h, 0))
        .unwrap();
    assert_eq!(
        h.run(power.pmic.mode(power.bus, &h, rail.rail())),
        Ok(Mode::Off)
    );
}
