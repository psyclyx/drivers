//! Shared PMIC output, disjoint ownership and interrupted transitions.
mod common;
use common::{fast, world};
use hw::time::us;
use i2c_model::SimI2c;
use qm35::{Controller, Invalid, Rails, State, power::Supply};
use qm35_model::Model;
use regulator::FixedLevel;
use s2mpg14::{
    Chip::S2mpg15 as Sub,
    Controller as Pmic, Mode, Rail,
    bank::PM,
    supply::{Power, Switch},
};
use s2mpg14_model::{bank, bus, config};

fn outputs() -> [Supply<Switch>; 3] {
    [
        (Rails::VDD1 | Rails::VDD3, 2),
        (Rails::VDD2, 4),
        (Rails::VDD4, 9),
    ]
    .map(|(terminals, n)| {
        let provider = Switch::new(Sub, Rail::Ldo(n), Mode::Normal).unwrap();
        Supply::new(provider, terminals, 1).unwrap()
    })
}
fn config_all() -> qm35::Config<qm35_model::Pin> {
    let mut cfg = fast();
    cfg.rails |= Rails::VDD2;
    cfg
}
#[test]
fn shared_rail() {
    let h = world();
    let mut b = SimI2c::new(bus(Sub));
    let mut pm = Pmic::new(config(Sub));
    h.run(pm.start(&mut b, &h)).unwrap();
    let mut supplies = outputs();
    let mut c = Controller::new(config_all()).unwrap();
    let mut link = Model::default();
    let mut power = Power {
        pmic: &mut pm,
        bus: &mut b,
    };
    bank(&mut power.bus.bus, PM).writes.clear();
    h.run(c.start_with(&mut link, &h, &mut supplies, &mut power))
        .unwrap();
    assert_eq!(c.rails(), Rails(15));
    assert_eq!(bank(&mut power.bus.bus, PM).writes.len(), 3);
    for s in &supplies {
        assert_eq!(s.demand(), 1);
        assert!(!s.pending());
        assert_eq!(
            h.run(power.pmic.mode(power.bus, &h, s.provider().rail())),
            Ok(Mode::Normal)
        );
    }
    h.run(c.stop_with(&mut link, &h, &mut supplies, &mut power))
        .unwrap();
    let writes = &bank(&mut power.bus.bus, PM).writes;
    assert_eq!(writes.len(), 6);
    // VDD1 is still required by VDD3, so VDD2's provider releases first.
    for (i, which) in [0, 1, 2, 1, 0, 2].into_iter().enumerate() {
        let d = Sub.descriptor(supplies[which].provider().rail()).unwrap();
        assert_eq!(writes[i].0, d.control);
        assert_eq!(writes[i].1 & d.mask, if i < 3 { d.mask } else { 0 });
    }
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn failed_last_vote_cannot_boot() {
    let h = world();
    let mut b = SimI2c::new(bus(Sub));
    let mut pm = Pmic::new(config(Sub));
    h.run(pm.start(&mut b, &h)).unwrap();
    let mut supplies = outputs();
    let mut c = Controller::new(config_all()).unwrap();
    let mut link = Model::default();
    let mut power = Power {
        pmic: &mut pm,
        bus: &mut b,
    };
    let field = Sub
        .descriptor(supplies[2].provider().rail())
        .unwrap()
        .control;
    bank(&mut power.bus.bus, PM).refuse = Some(field);
    assert!(
        h.run(c.start_with(&mut link, &h, &mut supplies, &mut power))
            .is_err()
    );
    assert!(supplies[2].pending());
    assert_eq!(c.state(), State::Failed);
    assert_eq!(c.rails(), Rails(15));
    assert_eq!(h.run(c.reset(&mut link, &h)), Err(Invalid::State.into()));
    h.run(c.stop_with(&mut link, &h, &mut supplies, &mut power))
        .unwrap();
    assert!(supplies.iter().all(|s| s.demand() == 0 && !s.pending()));
    h.run(c.start_with(&mut link, &h, &mut supplies, &mut power))
        .unwrap();
    let field = Sub
        .descriptor(supplies[1].provider().rail())
        .unwrap()
        .control;
    bank(&mut power.bus.bus, PM).refuse = Some(field);
    assert!(
        h.run(c.stop_with(&mut link, &h, &mut supplies, &mut power))
            .is_err()
    );
    assert_eq!(c.rails(), Rails(14));
    assert!(supplies[1].pending());
    h.run(c.stop_with(&mut link, &h, &mut supplies, &mut power))
        .unwrap();
    assert!(supplies.iter().all(|s| s.demand() == 0 && !s.pending()));
}
#[test]
fn cancelled_enable_reconciles() {
    for t in [10, 150, 290, 600, 1500, 3500] {
        let h = world();
        let mut b = SimI2c::new(bus(Sub));
        let mut pm = Pmic::new(config(Sub));
        h.run(pm.start(&mut b, &h)).unwrap();
        let mut supplies = outputs();
        let mut c = Controller::new(config_all()).unwrap();
        let mut link = Model::default();
        let mut power = Power {
            pmic: &mut pm,
            bus: &mut b,
        };
        assert!(
            h.run_within(
                us(t),
                c.start_with(&mut link, &h, &mut supplies, &mut power)
            )
            .is_none()
        );
        assert_ne!(c.rails(), Rails::NONE);
        h.run(c.stop_with(&mut link, &h, &mut supplies, &mut power))
            .unwrap();
        assert_eq!(c.rails(), Rails::NONE);
        for s in &supplies {
            assert_eq!(s.demand(), 0);
            assert!(!s.pending());
            assert_eq!(
                h.run(power.pmic.mode(power.bus, &h, s.provider().rail())),
                Ok(Mode::Off)
            );
        }
    }
}
#[test]
fn validation_before_reset() {
    let h = world();
    let mut c = Controller::new(config_all()).unwrap();
    let mut link = Model::default();
    let bind = |mask| Supply::new(FixedLevel(1), Rails(mask), 1);
    for mut supplies in [
        [bind(1).unwrap(), bind(12).unwrap()],
        [bind(7).unwrap(), bind(12).unwrap()],
    ] {
        assert_eq!(
            h.run(c.start_with(&mut link, &h, &mut supplies, &mut ())),
            Err(Invalid::Wiring.into())
        );
    }
    assert!(bind(0).is_err());
    assert!(bind(0x10).is_err());
    assert!(Supply::new(FixedLevel(1), Rails::VDD1, 0).is_err());
    assert_eq!(c.state(), State::New);
    assert_eq!(link.pins.len(), 0);
}
