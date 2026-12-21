//! Binary power, cancellation and recoverable pin errors.
use fixed_regulator::{Config, Controller, Error, Fault, Invalid, State, Timing};
use fixed_regulator_model::{Injection, Model, ModelConfig};
use gpio::Line;
use hw::{Kind, NopHal, time::ms};
use regulator::{Level, Manager, Status};
use sim::{DMA_BASE, FlatRegs, Sim};

fn world() -> (Sim<FlatRegs>, Model, Controller<()>) {
    let s = Sim::new(FlatRegs::new(0), DMA_BASE);
    let pins = Model::new(ModelConfig {
        initial: false,
        active_low: true,
        latency: ms(1),
        timing: Timing {
            startup: ms(10),
            off_on: ms(5),
        },
    });
    let c = Controller::new(pins.resource()).unwrap();
    (s, pins, c)
}
#[test]
fn voltage_and_lifetime() {
    let (s, mut pins, mut c) = world();
    assert!(c.config().supports(1_799_999, 1_800_001));
    assert!(!c.config().supports(1_800_001, u32::MAX));
    assert!(!Config::wired(None).supports(0, u32::MAX));
    assert!(matches!(
        Controller::new(Config::wired(Some(0))),
        Err(Error::Invalid(Invalid::Voltage))
    ));
    assert_eq!(c.state(), State::Attached);
    assert_eq!(
        s.run(c.set_enabled(&mut pins, &mut (), &s, true)),
        Err(Invalid::State.into())
    );
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(c.status(), Some(Status::Off));
    assert_eq!(
        s.run(c.start(&mut pins, &mut (), &s)),
        Err(Invalid::State.into())
    );
    assert_eq!(
        s.run(c.port(&mut pins).level(&mut (), &s, 2)),
        Err(Invalid::Level(2).into())
    );
    let before = s.now();
    s.run(c.set_enabled(&mut pins, &mut (), &s, true)).unwrap();
    s.run(c.set_enabled(&mut pins, &mut (), &s, true)).unwrap();
    assert_eq!(s.now().since(before), ms(16));
    assert!(pins.ready(s.now()));
    assert!(!pins.pins.levels()[0]);
    assert_eq!(pins.pins.attempts.len(), 2);
    s.run(c.stop(&mut pins, &mut (), &s)).unwrap();
    assert!(!pins.enabled());
    assert_eq!(c.state(), State::Stopped);
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(c.state(), State::Off);
}
#[test]
fn permanent() {
    let (s, mut pins, _) = world();
    let mut wired = Controller::new(Config::wired(None)).unwrap();
    s.run(wired.start(&mut (), &mut (), &s)).unwrap();
    s.run(wired.port(&mut ()).level(&mut (), &s, 0)).unwrap();
    assert_eq!(wired.status(), Some(Status::On));
    s.run(wired.stop(&mut (), &mut (), &s)).unwrap();
    let mut cfg = pins.resource();
    cfg.always_on = true;
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert!(pins.ready(s.now()));
    s.run(c.set_enabled(&mut pins, &mut (), &s, false)).unwrap();
    assert_eq!(c.status(), Some(Status::On));
    s.run(c.stop(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(pins.pins.attempts.len(), 1);
    assert!(pins.ready(s.now()));
}
#[test]
fn boot_vote() {
    let (s, mut pins, _) = world();
    let mut cfg = pins.resource();
    cfg.boot_on = true;
    let mut c = Controller::new(cfg).unwrap();
    assert!(
        s.run_within(ms(5), c.start(&mut pins, &mut (), &s))
            .is_none()
    );
    assert_eq!(c.state(), State::Settling);
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert_eq!(pins.pins.attempts.len(), 1);
    s.run(c.set_enabled(&mut pins, &mut (), &s, false)).unwrap();
    s.run(c.stop(&mut pins, &mut (), &s)).unwrap();
    assert!(pins.ready(s.now()));
    assert_eq!(pins.violations, 0);
}
#[test]
fn interrupted_startup() {
    let (s, mut pins, mut c) = world();
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    assert!(
        s.run_within(ms(7), c.set_enabled(&mut pins, &mut (), &s, true))
            .is_none()
    );
    assert_eq!(c.state(), State::Settling);
    assert_eq!(c.status(), None);
    assert_eq!(c.attempt(), None);
    assert!(pins.enabled());
    assert!(!pins.ready(s.now()));
    let before = s.now();
    s.run(c.set_enabled(&mut pins, &mut (), &s, true)).unwrap();
    assert_eq!(s.now().since(before), ms(9));
    assert_eq!(pins.pins.attempts.len(), 2);
    assert!(pins.ready(s.now()));
}
#[test]
fn interrupted_io() {
    let (s, mut pins, mut c) = world();
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    s.run(c.set_enabled(&mut pins, &mut (), &s, true)).unwrap();
    assert!(
        s.run_within(ms(0), c.set_enabled(&mut pins, &mut (), &s, false))
            .is_none()
    );
    assert_eq!(c.state(), State::Driving);
    assert_eq!(c.attempt(), Some(false));
    let before = s.now();
    assert!(
        s.run_within(ms(3), c.set_enabled(&mut pins, &mut (), &s, true))
            .is_none()
    );
    s.run(c.set_enabled(&mut pins, &mut (), &s, true)).unwrap();
    assert_eq!(s.now().since(before), ms(16));
    assert!(pins.ready(s.now()));
}
#[test]
fn ambiguous_failure() {
    let (s, mut pins, mut c) = world();
    pins.inject(Injection::Before(Kind::Device));
    assert_eq!(
        s.run(c.start(&mut pins, &mut (), &s)),
        Err(Fault::Gate(Kind::Device).into())
    );
    assert_eq!(c.status(), Some(Status::Error));
    s.run(c.start(&mut pins, &mut (), &s)).unwrap();
    let mut manager = Manager::<1>::new();
    s.run(
        manager
            .port(&mut c.port(&mut pins), 0)
            .unwrap()
            .level(&mut (), &s, 1),
    )
    .unwrap();
    pins.inject(Injection::After(Kind::Timeout));
    assert_eq!(
        s.run(
            manager
                .port(&mut c.port(&mut pins), 0)
                .unwrap()
                .level(&mut (), &s, 0)
        ),
        Err(Kind::Device)
    );
    assert!(!pins.enabled());
    assert_eq!(c.attempt(), Some(false));
    assert_eq!(manager.demand(), 1);
    assert!(manager.pending());
    let before = s.now();
    s.run(manager.recover(&mut c.port(&mut pins), &mut (), &s))
        .unwrap();
    assert_eq!(s.now().since(before), ms(16));
    assert!(pins.ready(s.now()));
    assert_eq!(pins.violations, 0);
    assert!(!manager.pending());
    pins.vanish();
    assert_eq!(s.run(c.stop(&mut pins, &mut (), &s)), Err(Error::Gone));
}
#[test]
fn pmic() {
    use qpnp::{
        Pin,
        pins::{Buffer, Mode, Pad},
    };
    let (s, _, _) = world();
    let mut bus = qpnp_model::bus();
    let mut pin = s
        .run(Pin::probe(&mut bus, &s, qpnp_model::BANK, 2))
        .unwrap();
    s.run(pin.configure(
        &mut bus,
        &s,
        Mode::Output(false),
        Pad {
            source: 0,
            bias: gpio::Bias::None,
            buffer: Buffer::PushPull,
            strength: 0,
        },
    ))
    .unwrap();
    let mut c = Controller::new(Config::switched(
        Line {
            pin: (),
            active_low: false,
        },
        None,
    ))
    .unwrap();
    s.run(c.start(&mut pin, &mut bus, &s)).unwrap();
    for level in [1, 0, 1] {
        s.run(c.port(&mut pin).level(&mut bus, &s, level)).unwrap();
        assert_eq!(s.run(pin.get(&mut bus, &s)).unwrap(), level != 0);
    }
    s.run(c.stop(&mut pin, &mut bus, &s)).unwrap();
    assert!(!s.run(pin.get(&mut bus, &s)).unwrap());
}
#[test]
fn futures() {
    let (_, mut pins, mut c) = world();
    let h = NopHal;
    let mut b = ();
    {
        let f = c.start(&mut pins, &mut b, &h);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.set_enabled(&mut pins, &mut b, &h, true);
        hw::testing::assert_send(&f);
        println!("level {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut pins, &mut b, &h);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
