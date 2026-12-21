//! Real PMIC votes. The first supply is also held by analog display client.
use i2c_model::SimI2c;
use regulator::{Level, Manager};
use s2mpg14::{
    Chip::S2mpg15 as Sub,
    Controller as Pmic, Mode, Rail,
    bank::PM,
    supply::{Power, Switch},
};
use s2mpg14_model::{bank, bus, config};
use touch::power::{Mode as Pins, Platform};
use touch_power::{Controller, Source};
use touch_power_model::{Bank, ModelConfig, clock};

#[test]
fn shared_pmic() {
    let h = clock();
    let mut bus = SimI2c::new(bus(Sub));
    let mut pm = Pmic::new(config(Sub));
    h.run(pm.start(&mut bus, &h)).unwrap();
    let mut power = Power {
        pmic: &mut pm,
        bus: &mut bus,
    };
    let [mut analog, mut bus_supply] =
        [3, 6].map(|n| Switch::new(Sub, Rail::Ldo(n), Mode::Normal).unwrap());
    let (mut first, mut second) = (Manager::<2>::new(), Manager::<2>::new());
    bank(&mut power.bus.bus, PM).writes.clear();
    h.run(first.port(&mut analog, 0).unwrap().level(&mut power, &h, 1))
        .unwrap();
    let mut cfg = touch_power_model::config();
    for r in &mut cfg.rails {
        r.source = Source::Vote(1);
    }
    let mut c = Controller::new(cfg).unwrap();
    let mut gpio = Bank::new(ModelConfig::default());
    {
        let mut providers = [
            first.port(&mut analog, 1).unwrap(),
            second.port(&mut bus_supply, 1).unwrap(),
        ];
        let mut p = c
            .port(
                &mut gpio,
                &mut providers,
                &mut power,
                Bank::select,
                async || Ok(()),
            )
            .unwrap();
        h.run(p.quiesce(&h)).unwrap();
        h.run(p.supplies(&h, true)).unwrap();
        p.select(Pins::Active).unwrap();
        h.run(p.reset(&h)).unwrap();
        p.select(Pins::Released).unwrap();
        h.run(p.supplies(&h, false)).unwrap();
    }
    assert_eq!(first.demand(), 1);
    assert_eq!(second.demand(), 0);
    assert_eq!(
        h.run(power.pmic.mode(power.bus, &h, analog.rail())),
        Ok(Mode::Normal)
    );
    h.run(first.port(&mut analog, 0).unwrap().level(&mut power, &h, 0))
        .unwrap();
    let writes = &bank(&mut power.bus.bus, PM).writes;
    assert_eq!(writes.len(), 4);
    for (i, provider) in [&analog, &bus_supply, &bus_supply, &analog]
        .into_iter()
        .enumerate()
    {
        let d = Sub.descriptor(provider.rail()).unwrap();
        assert_eq!(writes[i].0, d.control);
        assert_eq!(writes[i].1 & d.mask, if i < 2 { d.mask } else { 0 });
    }
}
