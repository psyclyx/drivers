//! Charger use cases on a shared serial bus with the TCPC and SGPIO.
use core::pin::pin;
use gpio::{
    Bias, Line,
    output::{Pair, Pin as Output},
};
use hw::{exec::step, time::ms};
use i2c_model::SimI2c;
use max77759_model::{ADDRESS, CONFIG, Port, Target};
use max77779::{
    Charger, Controller, Direction, Error, Input, Invalid, Limits, Pin,
    paths::{Boost, Buck, Config, Route, Router, State, Switch, Timeouts, bypass, otg_limit},
};
use max77779_model::{ByteBank, Bytes, CHG, LIMITS, ModelConfig, PMIC};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};
const WIRELESS: Buck = Buck {
    limits: Limits {
        input: Input::Wireless,
        ..LIMITS
    },
    charge: true,
};
const USB: Route = Route::Usb(Boost::External, None);
const INTERNAL: Route = Route::Usb(Boost::Internal { ma: 1200, mv: 5100 }, None);
const FRS: Route = Route::Usb(Boost::FastSwap { ma: 1500, mv: 5000 }, None);

fn registers(b: &mut SimI2c) -> &mut Bytes {
    &mut b.bus.target_mut::<ByteBank>(CHG).unwrap().device
}
fn tcpc(b: &mut SimI2c) -> &mut Port {
    &mut b.bus.target_mut::<Target>(ADDRESS).unwrap().device
}
fn line<P>(pin: P) -> Line<P> {
    Line {
        pin,
        active_low: false,
    }
}
fn wired() -> Config<Output<(), Pin>> {
    let mut cfg = Config::new(Timeouts::LINUX);
    cfg.bind(Switch::External, line(Output::First(()))).unwrap();
    for (i, signal) in [
        Switch::Booster,
        Switch::Wireless,
        Switch::Hold,
        Switch::TxReady,
        Switch::TxAvailable,
        Switch::Pogo,
        Switch::Direct,
    ]
    .into_iter()
    .enumerate()
    {
        cfg.bind(signal, line(Output::Second(Pin::new(i as u8).unwrap())))
            .unwrap();
    }
    cfg
}
struct Bank {
    tc: max77759::Controller,
    main: Controller,
}
impl Bank {
    fn lines(&mut self) -> Pair<'_, max77759::Controller, Controller> {
        Pair(&mut self.tc, &mut self.main)
    }
}
fn setup() -> (Sim<FlatRegs>, SimI2c, Bank) {
    bind(max77759::Controller::new(CONFIG))
}
fn bind(mut tc: max77759::Controller) -> (Sim<FlatRegs>, SimI2c, Bank) {
    let s = Sim::new(FlatRegs::new(4), DMA_BASE);
    let targets = ModelConfig::default()
        .bus()
        .with(ADDRESS, Target::new(Port::default()));
    let mut bus = SimI2c::new(targets);
    let mut main = Controller::new(PMIC);
    s.run(tc.start(&mut bus, &s)).unwrap();
    s.run(main.start(&mut bus, &s)).unwrap();
    for i in 0..7 {
        s.run(main.configure(
            &mut bus,
            &s,
            Pin::new(i).unwrap(),
            Direction::Output(false),
            Bias::None,
        ))
        .unwrap();
    }
    let regs = &mut registers(&mut bus).reg;
    regs[0xc1] = 0x42;
    regs[0xc7] = 3;
    (s, bus, Bank { tc, main })
}
fn gpio(bus: &mut SimI2c, index: u8) -> bool {
    bus.bus
        .target_mut::<ByteBank>(PMIC.addr)
        .unwrap()
        .device
        .reg[0xed + usize::from(index)]
        & 1
        != 0
}
#[test]
fn external_boost_trip_stops_the_upstream_converter() {
    use max77759::boost;
    let tc =
        max77759::Controller::with_boost_protection(CONFIG, boost::Config::linux(8250)).unwrap();
    let (s, mut bus, mut bank) = bind(tc);
    let mut router = Router::new(Charger::new(CHG), wired());
    s.run(router.set(&mut bank.lines(), &mut bus, &s, USB))
        .unwrap();
    assert!(gpio(&mut bus, 0));
    tcpc(&mut bus).vbus(9500);
    tcpc(&mut bus).source_high(true);
    assert!(s.run(bank.tc.take_irq(&mut bus, &s)).unwrap().power());
    assert_eq!(bank.tc.boost_state(), Some(boost::State::Tripped(9500)));
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
    // The switch is open. Drop the host's cached route and upstream drive.
    s.run(router.stop(&mut bank.lines(), &mut bus, &s)).unwrap();
    assert!(!gpio(&mut bus, 0));
    assert!(
        s.run(router.set(&mut bank.lines(), &mut bus, &s, USB))
            .is_err()
    );
    assert!(!gpio(&mut bus, 0));
    assert_eq!(router.route(), None);
    tcpc(&mut bus).source_high(false);
    tcpc(&mut bus).vbus(0);
    s.run(bank.tc.rearm_boost(&mut bus, &s)).unwrap();
    s.run(router.set(&mut bank.lines(), &mut bus, &s, USB))
        .unwrap();
    assert!(gpio(&mut bus, 0));
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 1);
    s.run(router.stop(&mut bank.lines(), &mut bus, &s)).unwrap();
}
#[test]
fn external_and_wireless() {
    let (s, mut bus, mut bank) = setup();
    let mut router = Router::new(Charger::new(CHG), wired());
    let mut outputs = bank.lines();
    let start = s.now();
    s.run(router.set(&mut outputs, &mut bus, &s, USB)).unwrap();
    assert_eq!(s.now().since(start), ms(10));
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 1);
    assert!(gpio(&mut bus, 0));
    let len = bus.bus.events().len();
    s.run(router.set(&mut outputs, &mut bus, &s, USB)).unwrap();
    assert_eq!(bus.bus.events().len(), len);
    let mixed = Route::Usb(Boost::External, Some(WIRELESS));
    s.run(router.set(&mut outputs, &mut bus, &s, mixed))
        .unwrap();
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 1);
    assert_eq!(registers(&mut bus).reg[0xbc], 5);
    assert_eq!(registers(&mut bus).reg[0xc8] & 0x60, 0x40);
    assert!(gpio(&mut bus, 1));
    assert!(router.idle().is_err());
    let limits = max77779_model::DETECTORS.current.map(|det| det.limit);
    s.run(router.droop_limits(&mut bus, &s, limits)).unwrap();
    assert_eq!(registers(&mut bus).reg[0xd2], 12);
    assert_eq!(registers(&mut bus).reg[0xd6], 16);
    s.run(router.secure(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(router.set(&mut outputs, &mut bus, &s, FRS)),
        Err(Error::Invalid(Invalid::Route))
    );
    assert_eq!(router.route(), Some(mixed));
    s.run(router.set(&mut outputs, &mut bus, &s, Route::Buck(WIRELESS)))
        .unwrap();
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
    assert!(!gpio(&mut bus, 0) && gpio(&mut bus, 1));
    s.run(router.stop(&mut outputs, &mut bus, &s)).unwrap();
    assert!(router.idle().is_ok());
    assert_eq!(registers(&mut bus).reg[0xc8], 0x88);
    assert_eq!(registers(&mut bus).reg[0xbc], 0);
    assert!(!gpio(&mut bus, 1));
}
#[test]
fn internal_and_direct() {
    let (s, mut bus, mut bank) = setup();
    let mut outputs = bank.lines();
    let mut router = Router::new(Charger::new(CHG), wired());
    for (request, mode, select, ilim, vbyp) in [
        (INTERNAL, 10, 0, 0x48, 2),
        (FRS, 10, 0, 0x4b, 0),
        (Route::Standby, 0, 0x60, 0x42, 3),
        (Route::WirelessTx, 8, 0, 0xa2, 40),
        (Route::WirelessHold(5300), 9, 0, 0x42, 6),
        (Route::Pogo(None), 0, 0, 0x42, 3),
        (Route::PogoUsb, 8, 0, 0x42, 3),
        (Route::Suspend, 0, 0, 0x42, 3),
        (
            Route::Direct {
                input: Input::Wired,
                input_ua: 1_000_000,
                reverse: false,
            },
            0x21,
            0x20,
            0x42,
            3,
        ),
        (
            Route::Direct {
                input: Input::Wireless,
                input_ua: 800_000,
                reverse: false,
            },
            0x20,
            0x40,
            0x42,
            3,
        ),
    ] {
        s.run(router.set(&mut outputs, &mut bus, &s, request))
            .unwrap();
        s.run(router.kick(&mut bus, &s)).unwrap();
        let regs = &registers(&mut bus).reg;
        assert_eq!(regs[0xbc], mode);
        assert_eq!(regs[0xc8] & 0x60, select);
        assert_eq!(regs[0xc1], ilim);
        assert_eq!(regs[0xc7], vbyp);
        assert_eq!(gpio(&mut bus, 3), request == Route::WirelessTx);
        assert_eq!(gpio(&mut bus, 6), mode == 0x20);
    }
    s.run(router.stop(&mut outputs, &mut bus, &s)).unwrap();
    assert_eq!(registers(&mut bus).reg[0xbc], 0);
}
#[test]
fn faults_and_retry() {
    let (s, mut bus, mut bank) = setup();
    let mut outputs = bank.lines();
    let mut router = Router::new(Charger::new(CHG), wired());
    tcpc(&mut bus).fail = Some(0x92);
    assert!(s.run(router.set(&mut outputs, &mut bus, &s, USB)).is_err());
    assert_eq!(router.state(), State::Stopped);
    assert!(!gpio(&mut bus, 0));
    s.run(router.set(&mut outputs, &mut bus, &s, Route::PogoUsb))
        .unwrap();
    tcpc(&mut bus).fail = Some(0x92);
    assert!(s.run(router.stop(&mut outputs, &mut bus, &s)).is_err());
    assert_eq!(router.state(), State::Failed);
    assert_eq!(registers(&mut bus).reg[0xbc], 0);
    assert!(!gpio(&mut bus, 0));
    s.run(router.stop(&mut outputs, &mut bus, &s)).unwrap();
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
    assert_eq!(router.state(), State::Stopped);
    registers(&mut bus).ignore_next(0xc7);
    assert!(
        s.run(router.set(&mut outputs, &mut bus, &s, INTERNAL))
            .is_err()
    );
    assert_eq!(router.state(), State::Stopped);
    assert_eq!(registers(&mut bus).reg[0xc1], 0x42);
}
#[test]
fn interrupted() {
    let (s, mut bus, mut bank) = setup();
    let mut outputs = bank.lines();
    for cut in 0..2 {
        let mut router = Router::new(Charger::new(CHG), wired());
        {
            let mut future = pin!(router.set(&mut outputs, &mut bus, &s, USB));
            for _ in 0..=cut {
                assert!(step(future.as_mut()).is_pending());
                s.advance(ms(5));
            }
        }
        assert_eq!(router.state(), State::Changing);
        assert!(router.idle().is_err());
        assert_eq!(tcpc(&mut bus).regs[0x92] & 1, cut);
        assert!(gpio(&mut bus, 0));
        s.run(router.stop(&mut outputs, &mut bus, &s)).unwrap();
        assert!(!gpio(&mut bus, 0));
        assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
    }
}
#[test]
fn interrupted_disconnect_preserves_booster_hold() {
    for reroute in [false, true] {
        for elapsed in [1, 2, 4] {
            let (sim, mut bus, mut bank) = setup();
            let mut outputs = bank.lines();
            let mut router = Router::new(Charger::new(CHG), wired());
            sim.run(router.set(&mut outputs, &mut bus, &sim, USB))
                .unwrap();
            let edge = sim.now();
            if reroute {
                assert!(
                    sim.run_within(
                        ms(elapsed),
                        router.set(&mut outputs, &mut bus, &sim, Route::Suspend)
                    )
                    .is_none()
                );
            } else {
                assert!(
                    sim.run_within(ms(elapsed), router.stop(&mut outputs, &mut bus, &sim))
                        .is_none()
                );
            }
            assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
            assert!(gpio(&mut bus, 0));
            if elapsed < 4 {
                assert!(
                    sim.run_within(ms(4 - elapsed), router.stop(&mut outputs, &mut bus, &sim))
                        .is_none()
                );
                assert!(gpio(&mut bus, 0));
            }
            sim.run(router.stop(&mut outputs, &mut bus, &sim)).unwrap();
            assert!(!gpio(&mut bus, 0));
            assert_eq!(sim.now().since(edge), Timeouts::LINUX.boost);
            assert_eq!(router.state(), State::Stopped);
        }
    }
}
#[test]
fn reject() {
    let mut cfg = Config::new(Timeouts::LINUX);
    assert_eq!(cfg.plan(USB), Err(Error::Invalid(Invalid::Route)));
    cfg.bind(Switch::External, line(0)).unwrap();
    assert!(cfg.bind(Switch::Wireless, line(0)).is_err());
    assert!(cfg.plan(Route::Pogo(Some(WIRELESS))).is_err());
    assert!(
        cfg.plan(Route::Usb(
            Boost::External,
            Some(Buck {
                limits: LIMITS,
                charge: false
            })
        ))
        .is_err()
    );
}
#[test]
fn send() {
    let mut router = Router::new(Charger::new(CHG), wired());
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut tc = max77759::Controller::new(CONFIG);
    let mut main = Controller::new(PMIC);
    let mut outputs = Pair(&mut tc, &mut main);
    {
        let f = router.set(&mut outputs, &mut bus, &hw::NopHal, USB);
        hw::testing::assert_send(&f);
        println!("route {}", size_of_val(&f));
    }
    {
        let f = router.stop(&mut outputs, &mut bus, &hw::NopHal);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}
proptest! {
    #[test]
    fn source(ma in 500u16..=1500,mv in 5000u16..=13000){
        let req=Route::Usb(Boost::Internal{ma,mv},None);
        let plan=wired().plan(req).unwrap();
        prop_assert_eq!(plan.otg,otg_limit(ma));
        prop_assert_eq!(plan.bypass,bypass(mv));
        prop_assert_eq!(plan.mode,10);
        prop_assert_eq!(plan.select,0);
        prop_assert!(!plan.on(Switch::External));
        prop_assert_eq!(u16::from(plan.otg.unwrap()),ma/100-4);
        prop_assert_eq!(u16::from(plan.bypass.unwrap()),(mv.min(12000)-5000)/50);
    }
}

#[test]
fn overload_blocks_boost() {
    let (s, mut bus, mut bank) = setup();
    let mut router = Router::new(Charger::new(CHG), wired());
    registers(&mut bus).reg[0xb8] = 0x68;
    assert!(
        s.run(router.charger().status(&mut bus, &s))
            .unwrap()
            .overload()
    );
    assert_eq!(
        s.run(router.set(&mut bank.lines(), &mut bus, &s, USB)),
        Err(Error::Device(max77779::Fault::Source))
    );
    assert!(!gpio(&mut bus, 0));
    assert_eq!(tcpc(&mut bus).regs[0x92] & 1, 0);
    assert_eq!(registers(&mut bus).reg[0xbc], 0);
    s.run(router.stop(&mut bank.lines(), &mut bus, &s)).unwrap();
}

#[test]
fn live_topoff_recovery() {
    use core::task::Poll;
    use i2c_model::PauseAfter;
    let (s, mut bus, mut bank) = setup();
    let mut outputs = bank.lines();
    let mut router = Router::new(Charger::new(CHG), wired());
    assert_eq!(
        s.run(router.topoff(&mut bus, &s, 200, 600)),
        Err(Invalid::State.into())
    );
    let request = Route::Buck(WIRELESS);
    s.run(router.set(&mut outputs, &mut bus, &s, request))
        .unwrap();
    let count = bus.bus.events().len();
    assert_eq!(
        s.run(router.topoff(&mut bus, &s, 501, 600)),
        Err(Invalid::Limits.into())
    );
    assert_eq!(bus.bus.events().len(), count);
    let mut finished = None;
    for at in 1..=64 {
        registers(&mut bus).reg[0xbf] = 0x80;
        let result = {
            let mut b = PauseAfter::new(&mut bus, at);
            step(pin!(router.topoff(&mut b, &s, 250, 1200)))
        };
        if let Poll::Ready(done) = result {
            done.unwrap();
            finished = Some(at - 1);
        } else {
            s.run(router.secure(&mut bus, &s)).unwrap();
            assert_eq!(registers(&mut bus).reg[0xc2] & 0xc, 0);
            s.run(router.topoff(&mut bus, &s, 250, 1200)).unwrap();
        }
        assert_eq!(registers(&mut bus).reg[0xbf], 0x92);
        assert_eq!(registers(&mut bus).reg[0xc2] & 0xc, 0);
        assert_eq!(router.route(), Some(request));
        s.run(router.verify(&mut bus, &s)).unwrap();
        if finished.is_some() {
            break;
        }
    }
    let points = finished.unwrap();
    println!("{points} top-off cancellation points");
    assert!(points >= 6);
    registers(&mut bus).ignore_next(0xbf);
    assert!(s.run(router.topoff(&mut bus, &s, 500, 1800)).is_err());
    assert_eq!(registers(&mut bus).reg[0xc2] & 0xc, 0);
    assert_eq!(registers(&mut bus).reg[0xbf], 0x92);
    s.run(router.stop(&mut outputs, &mut bus, &s)).unwrap();
}
