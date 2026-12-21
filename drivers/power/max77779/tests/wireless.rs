//! The primary charger gates a real receiver using its own PMIC GPIOs.
//! The receiver's I²C address can overlap the gauge on a different bus.
use charger::{Buck, Input, Load, Route as Request};
use gpio::{Bias, Line, Output};
use hw::time::ms;
use i2c_model::SimI2c;
use max77779::{
    Charger, Controller, Debounce, Direction, Error, Fault, Invalid, Pin,
    adapter::{Bypass, Primary},
    inlim::{INLIM, Window},
    paths::{Config, Route, Router, State, Switch, Timeouts},
    protection::{Overcurrent, WirelessLimit},
};
use max77779_model::{ByteBank, Bytes, CHG, ModelConfig, PMIC};
use ra9530::{
    Mode, Receiver,
    outputs::{Bank, Control, Hold, Pin as Wire, Rail},
};
use ra9530_model::{CONFIG, RECEIVER, Radio, TRANSMITTER};
use sim::{DMA_BASE, FlatRegs, Sim};

const GUARD: Overcurrent = Overcurrent {
    warn_ua: 4_505_350,
    limit_ua: 5_000_000,
    debounce: 3,
    watchdog: true,
    enable: true,
};
const LOAD: Load = Load {
    charge_ua: 850_000,
    float_uv: 4_153_000,
    input_ua: 600_000,
};
const CHARGE: Request = Request::Charge(Input::Wireless, LOAD);
const PUMP: Request = Request::Direct {
    input: Input::Wireless,
    input_ua: 1_600_000,
    charge_ua: 3_200_000,
};
fn line<P>(pin: P) -> Line<P> {
    Line {
        pin,
        active_low: false,
    }
}
fn physical(index: u8) -> Line<Pin> {
    line(Pin::new(index).unwrap())
}
struct Run {
    hal: Sim<FlatRegs>,
    bus: SimI2c,
    wireless: SimI2c,
    radio: ra9530::Controller,
    main: Controller,
    router: Router<Wire>,
    bank: Bank<Pin>,
}
impl Run {
    fn new(mode: u8) -> Self {
        Self::configured(mode, false)
    }
    fn configured(mode: u8, notify: bool) -> Self {
        let hal = Sim::new(FlatRegs::new(4), DMA_BASE);
        let mut bus = SimI2c::new(ModelConfig::default().bus());
        let mut main = Controller::new(PMIC);
        hal.run(main.start(&mut bus, &hal)).unwrap();
        for i in 0..4 {
            let d = if i == 3 {
                Direction::Input(Debounce::Ms7, Some(gpio::Trigger::Both))
            } else {
                Direction::Output(false)
            };
            hal.run(main.configure(&mut bus, &hal, physical(i).pin, d, Bias::None))
                .unwrap();
        }
        let mut cfg = Config::new(Timeouts::LINUX);
        if notify {
            cfg = cfg.with_charge_disable_notification();
        }
        for (s, p) in [
            (Switch::Wireless, Wire::Receiver),
            (Switch::Hold, Wire::Hold),
            (Switch::TxReady, Wire::TxReady),
            (Switch::TxAvailable, Wire::TxAvailable),
            (Switch::Direct, Wire::Direct),
        ] {
            cfg.bind(s, line(p)).unwrap();
        }
        let bank = Bank::new(ra9530::outputs::Config {
            enable: physical(0),
            direct: Some(physical(1)),
            hold: Some(Hold {
                ldo: physical(2),
                detect: physical(3),
            }),
            control: Control::Shared,
            baseline: None,
            handshake: true,
            timeouts: ra9530::outputs::Timeouts {
                absent: ms(40),
                ..ra9530::outputs::Timeouts::LINUX
            },
        })
        .unwrap();
        let mut charger = Charger::new(CHG);
        hal.run(charger.set_overcurrent(&mut bus, &hal, GUARD))
            .unwrap();
        let router = Router::new(charger, cfg);
        let target = Radio::new(ra9530_model::ModelConfig {
            mode,
            ..ra9530_model::ModelConfig::default()
        });
        let mut wireless = SimI2c::new(i2c_model::TargetBus::new().with(CONFIG.addr, target));
        let mut radio = ra9530::Controller::new(CONFIG).unwrap();
        hal.run(radio.start(&mut wireless, &hal)).unwrap();
        Self {
            hal,
            bus,
            wireless,
            radio,
            main,
            router,
            bank,
        }
    }
    fn pins(&mut self) -> &mut Bytes {
        &mut self
            .bus
            .bus
            .target_mut::<ByteBank>(PMIC.addr)
            .unwrap()
            .device
    }
    fn charger(&mut self) -> &mut Bytes {
        &mut self.bus.bus.target_mut::<ByteBank>(CHG).unwrap().device
    }
    fn set(&mut self, request: Request) -> max77779::Result<()> {
        let mut port = self.bank.port(&mut self.main, None);
        let mut p = Primary {
            router: &mut self.router,
            outputs: &mut port,
            bypass: Bypass::External,
            protection: Some(GUARD),
        };
        self.hal.run(p.route(&mut self.bus, &self.hal, request))
    }
    fn check(&mut self) -> max77779::Result<()> {
        let mut port = self.bank.port(&mut self.main, None);
        let mut p = Primary {
            router: &mut self.router,
            outputs: &mut port,
            bypass: Bypass::External,
            protection: Some(GUARD),
        };
        self.hal.run(p.check(&mut self.bus, &self.hal))
    }
    fn boost(&mut self, route: Route) {
        let mut port = self.bank.port(&mut self.main, None);
        self.hal
            .run(self.router.set(&mut port, &mut self.bus, &self.hal, route))
            .unwrap();
    }
    fn limit(&mut self, w: &mut Window, on: bool) {
        self.hal
            .run(self.radio.input_limiter(
                &mut self.bus,
                &self.hal,
                &mut w.port(&mut self.router),
                line(()),
                true,
                on,
            ))
            .unwrap();
    }
    fn sample(&mut self, w: &mut Window, pending: u16) -> max77779::Result<Option<u32>> {
        self.hal.run(
            w.port(&mut self.router)
                .service(&mut self.bus, &self.hal, pending),
        )
    }
}

fn system(input: Input, input_ua: u32) -> Request {
    Request::System {
        input,
        input_ua,
        float_uv: LOAD.float_uv,
    }
}

#[test]
fn receiver_vote_applies_only_to_system_power_and_uses_the_lowest_ceiling() {
    let wireless = system(Input::Wireless, LOAD.input_ua);
    let mut plain = Run::new(2);
    plain.set(wireless).unwrap();
    assert_eq!(plain.charger().reg[0xc6] & 0x7f, 23);
    let mut r = Run::configured(2, true);
    r.set(CHARGE).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 23);
    r.set(wireless).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 7);
    assert_eq!(r.charger().reg[0xbc] & 0x3f, 4);
    let Some(Route::Buck(buck)) = r.router.route() else {
        panic!()
    };
    assert!(!buck.charge);
    assert_eq!(buck.limits.input_ua, 200_000);
    r.hal
        .run(r.router.wireless_current(&mut r.bus, &r.hal, 500_000))
        .unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 7);
    r.set(system(Input::Wireless, 150_000)).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 5);
    r.check().unwrap();
    assert_eq!(
        r.set(system(Input::Wireless, u32::MAX)),
        Err(Invalid::Limits.into())
    );
    r.set(CHARGE).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 23);
    r.set(PUMP).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 63);
    r.set(system(Input::Usb, 600_000)).unwrap();
    assert_eq!(r.charger().reg[0xc5], 0x97);
    r.check().unwrap();
}

#[test]
fn interrupted_limiter_rearm_finishes_without_another_sample() {
    let mut r = Run::configured(1, true);
    r.set(system(Input::Wireless, LOAD.input_ua)).unwrap();
    let mut w = Window::new(WirelessLimit::linux(900_000)).unwrap();
    r.hal
        .run(w.port(&mut r.router).drive(&mut r.bus, &r.hal, (), true))
        .unwrap();
    r.charger().supply([0, 0], [1800, 8000], false);
    r.charger().ignore_next(0xb3);
    assert_eq!(r.sample(&mut w, 0), Err(Fault::Mismatch(0xb3).into()));
    assert!(w.needs_rearm());
    assert_eq!(w.vote(), Some(200_000));
    let next = w.next();
    r.charger().supply([0, 0], [0, 8000], false);
    assert_eq!(r.sample(&mut w, 0), Ok(None));
    assert!(!w.needs_rearm());
    assert_eq!(w.vote(), Some(200_000));
    assert_eq!(w.next(), next);
    assert_eq!(r.charger().reg[0xb3] & 4, 0);
    r.hal.advance_to(next.unwrap());
    assert_eq!(r.sample(&mut w, 0), Ok(Some(100_000)));
    assert_eq!(r.charger().reg[0xc6] & 0x7f, 1);
}

#[test]
fn interrupted_rearm_completions_do_not_revote_or_consume_wcin() {
    use core::pin::pin;
    use hw::exec::step;
    use i2c_model::PauseAfter;
    use max77779::irq::Causes;
    let setup = || {
        let mut r = Run::configured(1, true);
        r.set(system(Input::Wireless, LOAD.input_ua)).unwrap();
        let mut w = Window::new(WirelessLimit::linux(900_000)).unwrap();
        r.hal
            .run(w.port(&mut r.router).drive(&mut r.bus, &r.hal, (), true))
            .unwrap();
        r.charger().supply([0, 0], [1800, 8000], false);
        r.charger().reg[0xb0] = 0x20;
        (r, w)
    };
    let (mut run, mut window) = setup();
    let start = run.bus.transfers;
    assert_eq!(run.sample(&mut window, Causes::WCIN.0), Ok(Some(200_000)));
    let count = run.bus.transfers - start;
    for index in count - 2..=count {
        let (mut r, mut w) = setup();
        let mut pause = PauseAfter::new(&mut r.bus, index as usize);
        assert!(
            step(pin!(w.port(&mut r.router).service(
                &mut pause,
                &r.hal,
                Causes::WCIN.0
            )))
            .is_pending()
        );
        assert!(w.needs_rearm());
        assert_eq!(w.vote(), Some(200_000));
        assert_eq!(r.sample(&mut w, Causes::WCIN.0), Ok(None));
        assert!(!w.needs_rearm());
        assert_eq!(r.charger().reg[0xb3] & 4, 0);
        assert_eq!(r.charger().reg[0xb0], 0x20);
    }
}

#[test]
fn interrupted_routed_recharge_recovers_through_cutoff() {
    use core::{pin::pin, task::Poll};
    use hw::exec::step;
    use i2c_model::PauseAfter;
    use max77779::termination::Completion;
    let setup = || {
        let mut r = Run::configured(2, true);
        r.set(CHARGE).unwrap();
        r.charger().finish_charge();
        (r, Completion::linux(4000).unwrap())
    };
    let (mut run, mut done) = setup();
    let before = run.bus.transfers;
    assert_eq!(
        run.hal
            .run(run.router.recharge(&mut run.bus, &run.hal, &mut done)),
        Ok(true)
    );
    let count = run.bus.transfers - before;
    assert!(count > 1);
    println!("routed recharge {count} transfers");
    run.check().unwrap();
    for index in 1..=count {
        let (mut r, mut done) = setup();
        let mut pause = PauseAfter::new(&mut r.bus, index as usize);
        let result = step(pin!(r.router.recharge(&mut pause, &r.hal, &mut done)));
        assert_eq!(result, Poll::Pending);
        if r.router.state() == State::Changing {
            assert_eq!(r.router.route(), None);
            assert_eq!(r.check(), Err(Invalid::State.into()));
        }
        r.set(Request::Off).unwrap();
        assert_eq!(r.charger().reg[0xbc] & 0x3f, 0);
        assert_eq!(r.charger().reg[0xc8] & 0x60, 0);
    }
}

#[test]
fn preserve_receiver_during_handoff() {
    let mut r = Run::new(2);
    r.set(CHARGE).unwrap();
    assert_eq!(r.charger().reg[0xc0] & 0x3f, 15);
    assert_eq!(r.pins().reg[0xed] & 1, 1);
    r.bank.online(true);
    r.pins().writes.clear();
    r.set(Request::Isolate(Input::Wireless)).unwrap();
    assert_eq!(r.charger().reg[0xbc], 0);
    assert_eq!(r.charger().reg[0xc8] & 0x60, 0);
    r.set(PUMP).unwrap();
    assert_eq!(r.charger().reg[0xbc], 0x20);
    assert_eq!(r.charger().reg[0xc8] & 0x60, 0x40);
    assert_eq!(r.pins().reg[0xee] & 1, 1);
    r.check().unwrap();
    r.set(Request::Isolate(Input::Wireless)).unwrap();
    assert_eq!(r.pins().reg[0xee] & 1, 0);
    r.set(CHARGE).unwrap();
    assert!(
        !r.pins()
            .writes
            .iter()
            .any(|&(reg, v)| reg == 0xed && v & 1 == 0)
    );
    r.set(Request::Off).unwrap();
    assert_eq!(r.pins().reg[0xed] & 1, 0);
    r.charger().reg[0xbc] = 5;
    r.set(Request::Off).unwrap();
    assert_eq!(r.charger().reg[0xbc], 0);
    assert_eq!(r.charger().reg[0xc8] & 0x60, 0);
}

#[test]
fn bias_before_detector_handoff() {
    let mut r = Run::new(2);
    r.set(CHARGE).unwrap();
    r.bank.online(true);
    r.pins().pad(physical(3).pin, true);
    r.pins().writes.clear();
    r.boost(Route::WirelessHold(5350));
    assert_eq!(r.pins().writes, [(0xef, 9), (0xed, 8)]);
    assert_eq!(r.charger().reg[0xbc], 9);
    assert_eq!(r.charger().reg[0xc7], 7);
    r.bank.online(false);
    assert!(r.bank.reported_online());
    r.pins().pad(physical(3).pin, false);
    assert!(
        r.hal
            .run(r.bank.port(&mut r.main, None).detect(&mut r.bus, &r.hal))
            .unwrap()
    );
    r.hal.advance(ms(40));
    assert!(
        !r.hal
            .run(r.bank.port(&mut r.main, None).detect(&mut r.bus, &r.hal))
            .unwrap()
    );
    assert!(!r.bank.reported_online());
    r.set(Request::Off).unwrap();
    assert_eq!(r.pins().reg[0xef] & 1, 0);
}

#[test]
fn boost_and_transmit() {
    let mut r = Run::new(0);
    r.boost(Route::Standby);
    assert_eq!(r.bank.rail(), Rail::Waiting);
    r.boost(Route::WirelessTx);
    assert_eq!(r.bank.rail(), Rail::Ready);
    assert_eq!(r.charger().reg[0xc7], 40);
    r.hal
        .run(
            r.bank
                .transmit(&mut r.wireless, &r.hal, &mut r.radio, TRANSMITTER),
        )
        .unwrap();
    r.hal
        .run(r.bank.check_tx(&mut r.wireless, &r.hal, &r.radio))
        .unwrap();
    r.hal
        .run(r.bank.stop_tx(&mut r.wireless, &r.hal, &mut r.radio))
        .unwrap();
    r.set(Request::Off).unwrap();
    assert_eq!(r.bank.rail(), Rail::Unavailable);
    assert_eq!(r.pins().reg[0xed] & 1, 0);
    assert_eq!(r.charger().reg[0xc7], 0);
}

#[test]
fn protected_routes_detect_drift_and_overload() {
    let mut r = Run::new(2);
    r.set(PUMP).unwrap();
    r.charger().reg[0xc6] ^= 1;
    assert_eq!(r.check(), Err(Error::Device(Fault::Mismatch(0xc6))));
    r.set(Request::Off).unwrap();
    r.set(CHARGE).unwrap();
    r.charger().reg[0xc8] ^= 32;
    assert_eq!(r.check(), Err(Error::Device(Fault::Mismatch(0xc8))));
    r.set(Request::Off).unwrap();
    r.set(Request::Direct {
        input: Input::Usb,
        input_ua: 2_000_000,
        charge_ua: 4_000_000,
    })
    .unwrap();
    assert_eq!(r.charger().reg[0xbc], 0x20);
    r.charger().current(4_750_000);
    r.check().unwrap();
    assert_ne!(r.charger().reg[0xb1] & 0x10, 0);
    r.charger().current(5_005_000);
    assert_eq!(r.check(), Err(Error::Device(Fault::Overcurrent)));
    r.set(Request::Off).unwrap();
    r.charger().current(0);
    r.charger().reg[0x20] &= !1;
    assert_eq!(r.set(PUMP), Err(Error::Device(Fault::Overcurrent)));
    assert_eq!(r.router.route(), Some(Route::Suspend));
}

#[test]
fn limiter_irq_and_soft_cap() {
    let mut r = Run::new(1);
    let mut w = Window::new(WirelessLimit::linux(900_000)).unwrap();
    r.set(CHARGE).unwrap();
    r.limit(&mut w, true);
    assert_eq!(w.next(), None);
    let receiver = Receiver {
        profile: Mode::Basic,
        output_mv: 5000,
        current_ma: 700,
        ..RECEIVER
    };
    r.hal
        .run(r.radio.receive(&mut r.wireless, &r.hal, receiver))
        .unwrap();
    r.limit(&mut w, true);
    r.charger().supply([355, 789], [1800, 8000], false);
    let d = r
        .hal
        .run(r.router.charger().measurements(&mut r.bus, &r.hal))
        .unwrap();
    assert_eq!((d.wired_ua, d.wired_raw), (58_930, 789));
    assert_eq!(d.wireless_uv, 5_000_000);
    assert_eq!(r.sample(&mut w, 0), Ok(Some(348_800)));
    assert_eq!(r.charger().reg[0xc6] & 127, 12);
    r.charger().reg[0xb0] = 0x20;
    r.charger().supply([0, 0], [1800, 8000], true);
    assert_eq!(r.sample(&mut w, 0x20 | INLIM), Ok(None));
    assert_eq!(r.charger().reg[0xb3] & 4, 4);
    assert_eq!(r.charger().reg[0xb0], 0x20);
    r.hal.advance(ms(5000));
    assert_eq!(r.sample(&mut w, 0), Ok(Some(373_800)));
    assert_eq!(r.charger().reg[0xb3] & 4, 0);
    r.charger().supply([0, 0], [0, 8000], false);
    r.hal.advance(ms(5000));
    assert_eq!(r.sample(&mut w, INLIM), Ok(Some(100_000)));
    r.limit(&mut w, false);
    assert_eq!(w.vote(), None);
    assert_eq!(r.charger().reg[0xc6] & 127, 1);
    r.set(CHARGE).unwrap();
    assert_eq!(r.charger().reg[0xc6] & 127, 23);
}

#[test]
fn limiter_rejects_stale_route_and_lost_programming() {
    let mut r = Run::new(1);
    let mut w = Window::new(WirelessLimit::linux(1_000_000)).unwrap();
    r.set(CHARGE).unwrap();
    r.hal
        .run(w.port(&mut r.router).drive(&mut r.bus, &r.hal, (), true))
        .unwrap();
    r.set(PUMP).unwrap();
    assert_eq!(r.sample(&mut w, 0), Err(Error::Invalid(Invalid::Route)));
    r.limit(&mut w, false);
    r.set(CHARGE).unwrap();
    r.hal
        .run(w.port(&mut r.router).drive(&mut r.bus, &r.hal, (), true))
        .unwrap();
    r.charger().supply([0, 0], [1000, 8000], false);
    r.charger().ignore_next(0xc6);
    assert_eq!(
        r.sample(&mut w, 0),
        Err(Error::Device(Fault::Mismatch(0xc6)))
    );
    assert_eq!(r.router.state(), State::Failed);
    r.limit(&mut w, false);
    r.set(Request::Off).unwrap();
    assert_eq!(r.charger().reg[0xbc], 0);
    assert_eq!(r.charger().reg[0xc8] & 0x60, 0);
}
#[test]
fn send() {
    use hw::{
        NopHal,
        testing::{ZeroMmio, assert_send},
    };
    let mut bus = exynos_usi::Controller::new(ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut main = Controller::new(PMIC);
    let mut router = Router::new(Charger::new(CHG), Config::new(Timeouts::LINUX));
    let mut primary = Primary {
        router: &mut router,
        outputs: &mut main,
        bypass: Bypass::Internal,
        protection: Some(GUARD),
    };
    let request = Request::Direct {
        input: Input::Usb,
        input_ua: 2_000_000,
        charge_ua: 4_000_000,
    };
    {
        let f = primary.route(&mut bus, &NopHal, request);
        assert_send(&f);
        println!("primary {}", size_of_val(&f));
    }
    {
        let f = primary.check(&mut bus, &NopHal);
        assert_send(&f);
        println!("check {}", size_of_val(&f));
    }
    {
        let mut done = max77779::termination::Completion::linux(4000).unwrap();
        let f = router.recharge(&mut bus, &NopHal, &mut done);
        assert_send(&f);
        println!("routed recharge {}", size_of_val(&f));
    }
    let mut w = Window::new(WirelessLimit::linux(2_000_000)).unwrap();
    let mut port = w.port(&mut router);
    let f = port.service(&mut bus, &NopHal, INLIM);
    assert_send(&f);
    println!("limiter {}", size_of_val(&f));
}
#[test]
fn edge_irq_and_lost_switch() {
    let mut r = Run::new(2);
    let pin = physical(3).pin;
    r.pins().pad(pin, true);
    let pending = r.hal.run(r.main.pending(&mut r.bus, &r.hal)).unwrap();
    assert_eq!(pending, max77779::Source::Gpio.bit());
    assert_eq!(
        r.hal.run(r.main.gpio_pending(&mut r.bus, &r.hal)),
        Ok(pin.bit())
    );
    r.hal
        .run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit()))
        .unwrap();
    r.hal.run(r.main.ack(&mut r.bus, &r.hal, pending)).unwrap();
    assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(0));
    r.set(CHARGE).unwrap();
    r.pins().ignore_next(0xee);
    assert_eq!(
        r.set(PUMP),
        Err(Error::Device(Fault::Output(hw::Kind::Device)))
    );
    assert_eq!(r.router.state(), State::Stopped);
    assert_eq!(r.charger().reg[0xbc], 0);
    assert_eq!(r.pins().reg[0xee] & 1, 0);
}

#[test]
fn wireless_irq_stays_latched_until_the_receiver_releases_it() {
    use max77779::Source;
    let mut r = Run::new(2);
    let detect = physical(3).pin;
    let irq = physical(5).pin;
    let mask = irq.bit() | detect.bit();
    let gpio = Source::Gpio.bit();
    for (pin, trigger) in [(irq, gpio::Trigger::Low), (detect, gpio::Trigger::Both)] {
        r.hal
            .run(r.main.configure(
                &mut r.bus,
                &r.hal,
                pin,
                Direction::Input(Debounce::Ms7, Some(trigger)),
                Bias::Up,
            ))
            .unwrap();
        assert!(r.hal.run(r.main.level(&mut r.bus, &r.hal, pin)).unwrap());
    }
    assert_eq!(r.pins().reg[0xe9], mask);
    assert_eq!(r.pins().reg[0xea], 0);
    assert_eq!(r.pins().reg[0xf2], 0x55);
    assert_eq!(r.pins().reg[0xf0], 0xd5);
    // Drop any setup edge as the detector input acquired its bias.
    r.hal
        .run(r.main.gpio_ack(&mut r.bus, &r.hal, mask))
        .unwrap();
    r.hal.run(r.main.ack(&mut r.bus, &r.hal, gpio)).unwrap();
    assert!(!r.bus.bus.irq_asserted(PMIC.addr));
    r.set(CHARGE).unwrap();
    r.wireless
        .bus
        .target_mut::<Radio>(CONFIG.addr)
        .unwrap()
        .raise(ra9530::regs::VOUT_ON);
    assert!(r.wireless.bus.irq_asserted(CONFIG.addr));
    r.pins().pad(irq, false);
    r.pins().pad(detect, false);
    assert!(r.bus.bus.irq_asserted(PMIC.addr));
    assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(gpio));
    assert_eq!(r.hal.run(r.main.gpio_pending(&mut r.bus, &r.hal)), Ok(mask));
    // A second event is received while the receiver holds IRQ low.
    let first = r.hal.run(r.radio.pending(&mut r.wireless, &r.hal)).unwrap();
    assert_eq!(first.bits, ra9530::regs::VOUT_ON);
    let packet = [0x31, 0x41, 0x59, 0x26];
    r.wireless
        .bus
        .target_mut::<Radio>(CONFIG.addr)
        .unwrap()
        .message(&packet);
    r.hal
        .run(r.radio.ack(&mut r.wireless, &r.hal, first))
        .unwrap();
    assert!(r.wireless.bus.irq_asserted(CONFIG.addr));
    assert!(!r.hal.run(r.main.level(&mut r.bus, &r.hal, detect)).unwrap());
    r.hal
        .run(r.main.gpio_ack(&mut r.bus, &r.hal, mask))
        .unwrap();
    r.hal.run(r.main.ack(&mut r.bus, &r.hal, gpio)).unwrap();
    assert_eq!(r.pins().reg[0xe8], irq.bit());
    assert!(r.bus.bus.irq_asserted(PMIC.addr));
    let second = r.hal.run(r.radio.pending(&mut r.wireless, &r.hal)).unwrap();
    assert!(second.message());
    let mut output = [0; 4];
    assert_eq!(
        r.hal
            .run(r.radio.message(&mut r.wireless, &r.hal, &mut output)),
        Ok(4)
    );
    assert_eq!(output, packet);
    r.hal
        .run(r.radio.ack(&mut r.wireless, &r.hal, second))
        .unwrap();
    assert!(!r.wireless.bus.irq_asserted(CONFIG.addr));
    r.pins().release_pad(irq);
    // The opposite detector edge arrives during handoff to the parent.
    r.pins().release_pad(detect);
    r.hal
        .run(r.main.gpio_ack(&mut r.bus, &r.hal, irq.bit()))
        .unwrap();
    r.hal.run(r.main.ack(&mut r.bus, &r.hal, gpio)).unwrap();
    assert_eq!(
        r.hal.run(r.main.gpio_pending(&mut r.bus, &r.hal)),
        Ok(detect.bit())
    );
    assert!(r.hal.run(r.main.level(&mut r.bus, &r.hal, detect)).unwrap());
    r.hal
        .run(r.main.gpio_ack(&mut r.bus, &r.hal, detect.bit()))
        .unwrap();
    r.hal.run(r.main.ack(&mut r.bus, &r.hal, gpio)).unwrap();
    assert!(!r.bus.bus.irq_asserted(PMIC.addr));
    assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(0));
    r.set(Request::Off).unwrap();
}

#[test]
fn active_inputs_at_arm_and_masked_edges() {
    let mut r = Run::new(2);
    let parent = max77779::Source::Gpio.bit();
    for (trigger, high) in [(gpio::Trigger::Low, false), (gpio::Trigger::High, true)] {
        let pin = physical(6).pin;
        r.hal
            .run(r.main.configure(
                &mut r.bus,
                &r.hal,
                pin,
                Direction::Input(Debounce::Disabled, None),
                Bias::Up,
            ))
            .unwrap();
        r.pins().pad(pin, high);
        r.hal.run(r.main.unmask(&mut r.bus, &r.hal, 0)).unwrap();
        let on = Direction::Input(Debounce::Ms15, Some(trigger));
        r.hal
            .run(r.main.configure(&mut r.bus, &r.hal, pin, on, Bias::Up))
            .unwrap();
        assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(0));
        assert_eq!(r.pins().reg[0xe8], 0);
        r.hal
            .run(r.main.unmask(&mut r.bus, &r.hal, parent))
            .unwrap();
        assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(parent));
        assert_eq!(
            r.hal.run(r.main.gpio_pending(&mut r.bus, &r.hal)),
            Ok(pin.bit())
        );
        r.pins().pad(pin, !high);
        assert_eq!(r.hal.run(r.main.pending(&mut r.bus, &r.hal)), Ok(0));
        r.hal.run(r.main.unmask(&mut r.bus, &r.hal, 0)).unwrap();
        r.pins().pad(pin, high);
        assert!(!r.bus.bus.irq_asserted(PMIC.addr));
        r.hal
            .run(r.main.unmask(&mut r.bus, &r.hal, parent))
            .unwrap();
        assert!(r.bus.bus.irq_asserted(PMIC.addr));
        r.hal
            .run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit()))
            .unwrap();
        assert_eq!(r.pins().reg[0xe8], pin.bit());
        r.pins().pad(pin, !high);
        r.hal
            .run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit()))
            .unwrap();
        r.hal.run(r.main.ack(&mut r.bus, &r.hal, parent)).unwrap();
        assert!(!r.bus.bus.irq_asserted(PMIC.addr));
    }
}

#[test]
fn rejected_pull_change_and_irq_configuration_drift() {
    let mut r = Run::new(2);
    let pin = physical(7).pin;
    let input = Direction::Input(Debounce::Ms7, Some(gpio::Trigger::Low));
    r.hal
        .run(r.main.configure(
            &mut r.bus,
            &r.hal,
            pin,
            Direction::Output(false),
            Bias::Down,
        ))
        .unwrap();
    for reg in [0xea, 0xe9, 0xf4] {
        r.pins().ignore_next(reg);
        assert_eq!(
            r.hal
                .run(r.main.configure(&mut r.bus, &r.hal, pin, input, Bias::Up)),
            Err(Fault::Mismatch(reg).into())
        );
        assert_eq!(r.pins().reg[0xe9] & r.pins().reg[0xea], 0);
        assert_eq!(r.main.gpio_incomplete(), pin.bit());
        assert_eq!(
            r.hal.run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit())),
            Err(Invalid::Pin.into())
        );
        assert_eq!(
            r.hal.run(r.main.set(&mut r.bus, &r.hal, pin, true)),
            Err(Invalid::Pin.into())
        );
    }
    r.hal
        .run(r.main.configure(&mut r.bus, &r.hal, pin, input, Bias::Up))
        .unwrap();
    assert_eq!(r.main.gpio_incomplete(), 0);
    r.pins().pad(pin, false);
    r.pins().reg[0xf4] ^= 0x80;
    assert_eq!(
        r.hal.run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit())),
        Err(Fault::Mismatch(0xf4).into())
    );
    assert_eq!(r.pins().reg[0xe8], pin.bit());
    r.bus.vanish();
    assert_eq!(
        r.hal.run(r.main.gpio_ack(&mut r.bus, &r.hal, pin.bit())),
        Err(Error::Gone)
    );
}
#[test]
fn cancellation_before_pin_commit_replays_the_whole_configuration() {
    use core::pin::pin;
    use hw::exec::step;
    use i2c_model::PauseAfter;

    let mut boundaries = 0;
    for n in 1..=12 {
        let mut r = Run::new(2);
        let pin = physical(6).pin;
        let input = Direction::Input(Debounce::Ms15, Some(gpio::Trigger::Low));
        r.hal
            .run(r.main.configure(
                &mut r.bus,
                &r.hal,
                pin,
                Direction::Output(false),
                Bias::Down,
            ))
            .unwrap();
        let before = r.bus.transfers;
        let result = {
            let mut bus = PauseAfter::new(&mut r.bus, n);
            step(pin!(r.main.configure(
                &mut bus,
                &r.hal,
                pin,
                input,
                Bias::Up
            )))
        };
        if let core::task::Poll::Ready(result) = result {
            result.unwrap();
            break;
        }
        assert_eq!(r.main.gpio_incomplete(), pin.bit());
        assert_eq!(r.bus.transfers - before, n as u64);
        assert_eq!(r.pins().reg[0xe9] & r.pins().reg[0xea], 0);
        r.hal
            .run(r.main.configure(&mut r.bus, &r.hal, pin, input, Bias::Up))
            .unwrap();
        assert_eq!(r.main.gpio_incomplete(), 0);
        assert_eq!(r.pins().reg[0xe9], pin.bit());
        assert_eq!(r.pins().reg[0xea], 0);
        assert_eq!(r.pins().reg[0xf3], 0x65);
        boundaries += 1;
    }
    assert_eq!(boundaries, 8);
}
