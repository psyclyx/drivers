//! Key combinations over GPIO frames and ordered PMIC power transitions.
use exynos_pinctrl::{Controller as Pins, Group, Mode};
use exynos_pinctrl_model::{Injection, PinModel};
use gpio::{Line, input::Local};
use gpio_keys::{
    Action, Button, Config, Controller, Event, Invalid,
    combo::{Combo, Key, Notice},
};
use hw::{Instant, time::ms};
use i2c_model::SimI2c;
use proptest::prelude::*;
use s2mpg14::{Chip, bank::PM};
use s2mpg14_model::{bank, bus, config};
use sim::{DMA_BASE, Sim};
fn down(code: u16) -> Key {
    Key { code, down: true }
}
fn up(code: u16) -> Key {
    Key { code, down: false }
}
fn at(t: u64) -> Instant {
    Instant::ZERO + ms(t)
}

#[test]
fn pmic_power_and_debounced_pin() {
    let group = Group::Alive;
    let h = Sim::new(PinModel::new(group), DMA_BASE);
    let pin = group.pin(0, 1).unwrap();
    let mut pins = Pins::new(h.mmio(), group);
    pins.configure(pin, Mode::Input, gpio::Bias::Up, 1).unwrap();
    let button = Button::key(
        Line {
            pin,
            active_low: true,
        },
        47,
    );
    let mut keys = Controller::new(Config { buttons: [button] }).unwrap();
    h.with_device(|d, _| d.inject(Injection::Input(pin, true)));
    h.run(keys.start(&mut Local(&mut pins), &mut (), &h))
        .unwrap();
    pins.interrupt(pin, keys.route(0).unwrap().trigger.unwrap(), None)
        .unwrap();

    let mut pair = Combo::new([down(47), down(20)], ms(300), Some(ms(100))).unwrap();
    let mut pmic = s2mpg14::Controller::new(config(Chip::S2mpg14));
    let mut i2c = SimI2c::new(bus(Chip::S2mpg14));
    h.run(pmic.start(&mut i2c, &h)).unwrap();
    bank(&mut i2c.bus, PM).reg[0] = 2;
    let ev = h.run(pmic.events(&mut i2c, &h)).unwrap();
    for level in ev.key.into_iter().flatten() {
        assert_eq!(pair.key(h.now(), 20, level), Ok(None));
    }
    assert_eq!(pair.deadline(), None);
    h.with_device(|d, _| d.inject(Injection::Input(pin, false)));
    assert!(pins.take_irq(pin).unwrap());
    keys.on_irq(0, h.now()).unwrap();
    h.advance_to(keys.deadline().unwrap());
    let scan = h
        .run(keys.service(&mut Local(&mut pins), &mut (), &h))
        .unwrap();
    assert_eq!(pair.event(h.now(), scan[0].unwrap()), Ok(None));
    assert!(pair.stay_awake());
    let due = h.now() + ms(300);
    assert_eq!(pair.deadline(), Some(due));
    h.advance_to(due);
    assert_eq!(pair.service(h.now()), Ok(Some(Notice::Press)));

    // Two transitions under one PMIC interrupt, ending pressed.
    let regs = &mut bank(&mut i2c.bus, PM).reg;
    regs[0] = 3;
    regs[10] = 1;
    let ev = h.run(pmic.events(&mut i2c, &h)).unwrap();
    assert_eq!(ev.key, [Some(false), Some(true)]);
    let mut results = ev
        .key
        .into_iter()
        .flatten()
        .map(|v| pair.key(h.now(), 20, v));
    assert_eq!(results.next(), Some(Ok(Some(Notice::Release))));
    assert_eq!(results.next(), Some(Ok(None)));
    h.advance_to(pair.deadline().unwrap());
    assert_eq!(pair.service(h.now()), Ok(Some(Notice::Deferred)));
    assert_eq!(pair.deadline(), Some(due + ms(300)));
    assert_eq!(pair.stop(), None);
    assert!(!pair.stay_awake());
}

#[test]
fn guards_repeats_and_late_release() {
    assert!(Combo::new([up(11)], ms(1), None).is_err());
    assert!(Combo::new([up(11), down(11)], ms(1), None).is_err());
    let mut c = Combo::new([down(8), up(9)], ms(30), Some(ms(100))).unwrap();
    c.key(at(0), 9, true).unwrap();
    c.key(at(0), 8, true).unwrap();
    assert_eq!(c.deadline(), None);
    c.key(at(2), 9, false).unwrap();
    let switch = Event {
        code: 9,
        action: Action::Switch,
        value: 1,
    };
    assert_eq!(c.event(at(3), switch), Ok(None));
    let repeat = Event {
        code: 8,
        action: Action::Key,
        value: 2,
    };
    assert_eq!(c.event(at(4), repeat), Ok(None));
    assert_eq!(c.deadline(), Some(at(32)));
    assert_eq!(c.key(at(2), 9, true), Err(Invalid::State.into()));
    assert_eq!(c.service(at(31)), Ok(None));
    // Work still queued when the guard changed. Cancel before delivery.
    assert_eq!(c.key(at(32), 9, true), Ok(None));
    assert_eq!(c.service(at(32)), Ok(None));
    assert_eq!(c.deadline(), None);
    c.key(at(33), 9, false).unwrap();
    assert_eq!(c.service(at(63)), Ok(Some(Notice::Press)));
    assert_eq!(c.key(at(64), 9, true), Ok(Some(Notice::Release)));
    c.key(at(65), 9, false).unwrap();
    assert_eq!(c.service(at(95)), Ok(Some(Notice::Press)));
    assert_eq!(c.deadline(), Some(at(163)));
    assert_eq!(c.service(at(163)), Ok(Some(Notice::Deferred)));
    assert_eq!(c.stop(), Some(Notice::Release));
    assert_eq!(c.stop(), None);
    assert_eq!(c.deadline(), None);
}

proptest! {
  #[test]
  fn balanced_across_many_transitions(trace in proptest::collection::vec((0u16..4,any::<bool>(),0u64..9),0..128)){
    let mut c=Combo::new([down(0),down(1),up(2)],ms(5),None).unwrap();
    let mut levels=[false;4];
    let mut now=0;
    let mut begin=None;
    let mut delivered=false;
    for (code,down,delta) in trace{
       now+=delta;
       levels[usize::from(code)]=down;
       let holding=levels[0]&&levels[1]&&!levels[2];
       let release=(!holding&&delivered).then_some(Notice::Release);
       if !holding{begin=None;delivered=false;}
       else if begin.is_none(){begin=Some(now);}
       prop_assert_eq!(c.key(at(now),code,down),Ok(release));
       let fire=begin.is_some_and(|t|now>=t+5)&&!delivered;
       prop_assert_eq!(c.service(at(now)),Ok(fire.then_some(Notice::Press)));
       delivered|=fire;
       prop_assert_eq!(c.stay_awake(),holding);
       prop_assert_eq!(c.service(at(now)),Ok(None));
    }
    prop_assert_eq!(c.stop(),delivered.then_some(Notice::Release));
  }
}
