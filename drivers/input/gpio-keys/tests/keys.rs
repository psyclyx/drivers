//! GPIO-backed and interrupt-only button sequences.
use gpio::{Line, Trigger};
use gpio_keys::{Action, Button, Config, Controller, Error, Fault, Invalid, Source, State, Wake};
use gpio_keys_model::{Injection, Model, ModelConfig};
use hw::{Kind, NopHal, time::ms};
use sim::{DMA_BASE, FlatRegs, Sim};

#[test]
fn atomic_scan() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        active_low: [false, true],
        delay: ms(2),
    });
    let mut c = Controller::new(pins.buttons([3, 9])).unwrap();
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    for i in 0..2 {
        assert!(pins.press(i, true, c.route(i).unwrap()));
        c.on_irq(i, s.now()).unwrap();
    }
    let deadline = c.deadline().unwrap();
    s.advance_to(deadline);
    pins.inject(Injection::Failure(1, Kind::Timeout));
    assert_eq!(
        s.run(c.service(&mut pins, &mut (), &s)),
        Err(Error::Device(Fault::Pin(Kind::Timeout)))
    );
    assert_eq!(c.deadline(), Some(deadline));
    assert_eq!(c.pressed(0), Ok(false));
    assert_eq!(s.run_within(ms(3), c.service(&mut pins, &mut (), &s)), None);
    assert_eq!(c.deadline(), Some(deadline));
    assert_eq!(c.pressed(0), Ok(false));
    let batch = s.run(c.service(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(batch.map(|e| e.unwrap().code), [3, 9]);
    assert_eq!(c.deadline(), None);
    assert_eq!(pins.pins.attempts.len(), 8);
    c.suspend(&s).unwrap();
    pins.vanish();
    assert_eq!(s.run(c.resume(&mut pins, &mut (), &s)), Err(Error::Gone));
    assert_eq!(c.state(), State::Suspended);
    assert_eq!(c.stop(&s).map(|e| e.unwrap().value), [0, 0]);
}
#[test]
fn pmic() {
    use qpnp::{
        Pin,
        pins::{Buffer, Mode, Pad},
    };
    use qpnp_model::{BANK, KEY, Page};
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut bus = qpnp_model::bus();
    let mut pin = s.run(Pin::probe(&mut bus, &s, BANK, 2)).unwrap();
    s.run(pin.configure(
        &mut bus,
        &s,
        Mode::Input,
        Pad {
            source: 0,
            bias: gpio::Bias::Up,
            buffer: Buffer::PushPull,
            strength: 0,
        },
    ))
    .unwrap();
    bus.target::<Page>(KEY).unwrap().set(0x10, 1);
    let mut b = Button::key(
        Line {
            pin: (),
            active_low: true,
        },
        4,
    );
    b.debounce = ms(15);
    b.can_disable = true;
    b.wake = Wake::Any;
    let mut c = Controller::new(Config { buttons: [b] }).unwrap();
    assert_eq!(s.run(c.start(&mut pin, &mut bus, &s)).unwrap(), [None]);
    bus.target::<Page>(KEY).unwrap().set(0x10, 0);
    assert_eq!(c.on_irq(0, s.now()).unwrap(), [None; 2]);
    assert!(c.stay_awake());
    s.advance(ms(14));
    assert_eq!(s.run(c.service(&mut pin, &mut bus, &s)).unwrap(), [None]);
    s.advance(ms(1));
    assert_eq!(
        s.run(c.service(&mut pin, &mut bus, &s)).unwrap(),
        [b.event(true)]
    );
    assert!(!c.stay_awake());
    assert_eq!(c.enable(0, false, s.now()), Ok(b.event(false)));
    assert!(!c.route(0).unwrap().enabled);
    assert_eq!(c.on_irq(0, s.now()).unwrap(), [None; 2]);
    assert_eq!(c.deadline(), None);
    c.enable(0, true, s.now()).unwrap();
    s.advance(ms(15));
    assert_eq!(
        s.run(c.service(&mut pin, &mut bus, &s)).unwrap(),
        [b.event(true)]
    );
}
#[test]
fn wake_press() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        active_low: [true, false],
        delay: ms(0),
    });
    let mut cfg = pins.buttons([2, 3]);
    cfg.buttons[0].wake = Wake::Assert;
    let mut c = Controller::new(cfg).unwrap();
    assert_eq!(c.on_irq(0, s.now()), Err(Error::Invalid(Invalid::State)));
    assert!(!c.route(0).unwrap().enabled);
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(c.route(0).unwrap().trigger, Some(Trigger::Both));
    assert_eq!(
        c.enable(0, false, s.now()),
        Err(Error::Invalid(Invalid::Shared))
    );
    c.suspend(&s).unwrap();
    let wake = c.route(0).unwrap();
    assert!(wake.wakeup);
    assert_eq!(wake.trigger, Some(Trigger::Falling));
    assert!(!c.route(1).unwrap().enabled);
    assert!(pins.press(0, true, wake));
    let immediate = c.on_irq(0, s.now()).unwrap();
    assert_eq!(immediate, [cfg.buttons[0].event(true), None]);
    assert!(c.stay_awake());
    assert!(!pins.press(0, false, wake));
    assert!(!pins.press(1, true, c.route(1).unwrap()));
    assert_eq!(c.on_irq(1, s.now()).unwrap(), [None; 2]);
    assert_eq!(pins.pins.attempts.len(), 2);
    let resumed = s.run(c.resume(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(
        resumed,
        [cfg.buttons[0].event(false), cfg.buttons[1].event(true)]
    );
    assert!(!c.stay_awake());
    assert_eq!(c.state(), State::Running);
}
#[test]
fn irq_only() {
    use core::convert::Infallible;
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let one = Button::<Infallible> {
        source: Source::Irq,
        code: 2,
        debounce: ms(0),
        wake: Wake::Any,
        can_disable: false,
        action: Action::Key,
    };
    let two = Button {
        debounce: ms(4),
        code: 5,
        ..one
    };
    let mut c = Controller::new(Config {
        buttons: [one, two],
    })
    .unwrap();
    s.run(c.start(&mut (), &mut (), &s)).unwrap();
    assert_eq!(
        c.on_irq(0, s.now()).unwrap(),
        [one.event(true), one.event(false)]
    );
    assert_eq!(c.on_irq(1, s.now()).unwrap(), [two.event(true), None]);
    s.advance(ms(3));
    assert_eq!(c.on_irq(1, s.now()).unwrap(), [None; 2]);
    s.advance(ms(1));
    assert_eq!(s.run(c.service(&mut (), &mut (), &s)).unwrap(), [None; 2]);
    s.advance(ms(3));
    assert_eq!(
        s.run(c.service(&mut (), &mut (), &s)).unwrap(),
        [None, two.event(false)]
    );
    let bad = Button {
        action: Action::Switch,
        ..one
    };
    assert!(matches!(
        Controller::new(Config { buttons: [bad] }),
        Err(Error::Invalid(Invalid::Action))
    ));
}
#[test]
fn switches() {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let mut pins = Model::new(ModelConfig {
        active_low: [true, true],
        delay: ms(0),
    });
    let mut cfg = pins.buttons([3, 8]);
    cfg.buttons[0].action = Action::Switch;
    cfg.buttons[1].action = Action::Absolute(-3);
    cfg.buttons[1].debounce = ms(0);
    let mut c = Controller::new(cfg).unwrap();
    pins.inject(Injection::Input(0, false));
    pins.inject(Injection::Input(1, false));
    let batch = s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(batch.map(|e| e.unwrap().value), [1, -3]);
    for i in 0..2 {
        assert!(pins.press(i, false, c.route(i).unwrap()));
        c.on_irq(i, s.now()).unwrap();
    }
    assert_eq!(s.run(c.service(&mut pins, &mut (), &s)).unwrap(), [None; 2]);
    assert_eq!(c.pressed(1), Ok(false));
    assert_eq!(c.pressed(0), Ok(true));
    s.advance(ms(5));
    assert_eq!(
        s.run(c.service(&mut pins, &mut (), &s)).unwrap(),
        [cfg.buttons[0].event(false), None]
    );
    assert_eq!(c.on_irq(2, s.now()), Err(Error::Invalid(Invalid::Index(2))));
}
#[test]
fn futures() {
    let mut pins = Model::new(ModelConfig {
        active_low: [false; 3],
        delay: ms(0),
    });
    let mut c = Controller::new(pins.buttons([1, 2, 3])).unwrap();
    let mut bus = ();
    let h = NopHal;
    {
        let f = c.start(&mut pins, &mut bus, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.service(&mut pins, &mut bus, &h);
        hw::testing::assert_send(&f);
        println!("service {}", size_of_val(&f));
    }
    {
        let f = c.resume(&mut pins, &mut bus, &h);
        hw::testing::assert_send(&f);
        println!("resume {}", size_of_val(&f));
    }
}
