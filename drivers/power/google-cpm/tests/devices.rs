//! Real component bindings over one shared bus and two projected buses.
use charger::{
    Input, Point, Projection, Route,
    pd::{Port, Pps},
};
use charger_model::{Partner, Reaction, config};
use google_cpm::{Controller, Error, Fault, Hardware, Intent, Reading, Recovery, State};
use google_cpm_model::{TEST, USB, clock, request};
use gpio::{Bias, Line};
use hw::{
    Kind,
    time::{ms, s},
};
use i2c::Addr;
use i2c_model::{Indexed, SimI2c};
use ln8411::adapter::{Converter, Ramp};
use ln8411_model::{CONFIG as LN, Pump};
use max77759::{Mode, Orientation, policy::Link, regs};
use max77759_model::{ADDRESS, CONFIG as TCPC, Port as Device, Target};
use max77779::{
    Charger, Direction, Gauge, Pin, Sense, Timeouts,
    adapter::{Bypass, Primary},
    paths::{self, Router, Switch},
    protection::Overcurrent,
};
use max77779_model::{ByteBank, CHG, FG, ModelConfig, PMIC, WordBank};
use ra9530::{
    outputs::{Bank, Control, Pin as Wire},
    supply::{Supply, Tables},
};
use ra9530_model::{CONFIG as WLC, RECEIVER, Radio};
use thermal::Cooling;
use usb_pd::Completion;

const GUARD: Overcurrent = Overcurrent {
    warn_ua: 4_750_000,
    limit_ua: 5_000_000,
    debounce: 3,
    watchdog: true,
    enable: true,
};
fn partner(reaction: Reaction) -> Device {
    let mut m = Device::new(0x59, 2);
    m.vbus(5000);
    m.regs[regs::CC_STATUS as usize] = 0x13;
    let mut peer = Partner::default();
    peer.advertise();
    peer.script.extend([Reaction::Grant, reaction]);
    m.partner = Some(peer);
    m
}
fn reg(b: &mut SimI2c, addr: Addr, index: u8) -> u8 {
    b.bus.target_mut::<ByteBank>(addr).unwrap().device.reg[usize::from(index)]
}
fn pump(b: &mut SimI2c) -> &mut Pump {
    &mut b.bus.target_mut::<Indexed<Pump>>(LN.addr).unwrap().device
}
fn observe(b: &mut SimI2c, h: &sim::Sim<sim::FlatRegs>) -> Reading {
    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let r = &mut b.bus.target_mut::<WordBank>(FG).unwrap().device.reg;
    r[0x1b] = 23 * 256;
    let pack = h.run(gauge.sample(b, h)).unwrap().pack().unwrap();
    assert_eq!(pack.temperature_mc, 23_000);
    Reading { pack, at: h.now() }
}
#[test]
fn wired_pps_exact_contract_keepalive_and_rejection() {
    for reaction in [Reaction::Grant, Reaction::Reject] {
        let h = clock();
        let mut b = SimI2c::new(
            ModelConfig::default()
                .bus()
                .with(ADDRESS, Target::new(partner(reaction)))
                .with(
                    LN.addr,
                    Indexed::new(Pump::new(ln8411_model::ModelConfig::default())),
                ),
        );
        let mut tc = max77759::Controller::new(TCPC);
        h.run(tc.start(&mut b, &h)).unwrap();
        h.run(tc.role(&mut b, &h, Mode::Sink)).unwrap();
        h.run(tc.orient(&mut b, &h, Orientation::Cc1)).unwrap();
        let mut sent = 0;
        let mut link = Link {
            controller: &mut tc,
            line: Orientation::Cc1,
            cable: false,
            notify: |event: max77759::Irq| {
                sent += usize::from(event.tx == Some(Completion::Sent));
            },
        };
        let mut port = Port::new(config()).unwrap();
        let mut worker = port.worker(&mut link, &mut b, &h);
        h.run(worker.attach(false, false, false)).unwrap();
        h.run(worker.discover(false)).unwrap();
        let fixed = worker.port().best_fixed(0).unwrap();
        let contract = h.run(worker.request(fixed)).unwrap();
        let mut pps = Pps::new(&mut port, &mut link, 3, fixed).unwrap();
        let mut charger = Charger::new(CHG);
        h.run(charger.set_overcurrent(&mut b, &h, GUARD)).unwrap();
        let mut router = Router::new(charger, paths::Config::new(paths::Timeouts::LINUX));
        let mut buck = Primary {
            router: &mut router,
            outputs: &mut (),
            bypass: Bypass::Internal,
            protection: Some(GUARD),
        };
        let mut converter = ln8411::Controller::new(LN).unwrap();
        let mut dc = Converter {
            controller: &mut converter,
            ramp: None,
        };
        let mut c = Controller::new(TEST).unwrap();
        let mut path = Hardware::single(&mut b, &mut buck, &mut dc, Input::Usb, Some(&mut pps));
        h.run(path.start(&mut c, &h, None)).unwrap();
        let mut req = request(h.now(), Input::Usb);
        req.reading = Some(observe(path.bus, &h));
        req.usb.as_mut().unwrap().fixed = contract.point().unwrap();
        let result = h.run(path.service(&mut c, &h, req));
        if reaction == Reaction::Reject {
            assert_eq!(result, Err(Error::Device(Fault::Supply(Kind::Device))));
            assert_eq!(c.pending(), Some((Input::Usb, contract.point().unwrap())));
            assert_eq!(reg(path.bus, CHG, 0xbc), 0);
            assert_eq!(path.pump.controller.state(), ln8411::State::Stopped);
            h.run(path.recover(
                &mut c,
                &h,
                Recovery::Fixed(Input::Usb, contract.point().unwrap()),
            ))
            .unwrap();
            assert_eq!(c.state(), State::Idle);
            continue;
        }
        let point = Point {
            uv: 8_500_000,
            ua: 2_200_000,
        };
        assert_eq!(result.unwrap().point, Some(point));
        assert_eq!(reg(path.bus, CHG, 0xbc), 0x21);
        assert_eq!(path.pump.controller.state(), ln8411::State::Charging);
        h.advance(s(9));
        req.reading = Some(observe(path.bus, &h));
        let u = h.run(path.service(&mut c, &h, req)).unwrap();
        assert_eq!(u.point, Some(point));
        h.run(c.cooler(req).cool(&mut path, &h, 2)).unwrap();
        assert_eq!(c.state(), State::Buck);
        assert_eq!(reg(path.bus, CHG, 0xbc), 5);
        assert_eq!(path.pump.controller.state(), ln8411::State::Stopped);
        h.run(path.stop(&mut c, &h)).unwrap();
        assert_eq!(reg(path.bus, CHG, 0xbc), 0);
        assert_eq!(sent, 4);
        assert_eq!(port.contract(h.now()).unwrap().point(), contract.point());
    }
}

struct Buses {
    primary: SimI2c,
    aux: SimI2c,
}
fn line<P>(pin: P) -> Line<P> {
    Line {
        pin,
        active_low: false,
    }
}
fn receiver(
    h: &sim::Sim<sim::FlatRegs>,
    b: &mut SimI2c,
) -> (max77779::Controller, Bank<Pin>, Router<Wire>) {
    let mut io = max77779::Controller::new(PMIC);
    h.run(io.start(b, h)).unwrap();
    let enable = Pin::new(0).unwrap();
    let direct = Pin::new(1).unwrap();
    for pin in [enable, direct] {
        h.run(io.configure(b, h, pin, Direction::Output(false), Bias::None))
            .unwrap();
    }
    let mut switches = paths::Config::new(paths::Timeouts::LINUX);
    switches
        .bind(Switch::Wireless, line(Wire::Receiver))
        .unwrap();
    switches.bind(Switch::Direct, line(Wire::Direct)).unwrap();
    let mut bank = Bank::new(ra9530::outputs::Config {
        enable: line(enable),
        control: Control::Shared,
        direct: Some(line(direct)),
        hold: None,
        baseline: None,
        handshake: false,
        timeouts: ra9530::outputs::Timeouts::LINUX,
    })
    .unwrap();
    bank.online(true);
    let mut charger = Charger::new(CHG);
    h.run(charger.set_overcurrent(b, h, GUARD)).unwrap();
    (io, bank, Router::new(charger, switches))
}
#[test]
fn inductive_power_on_separate_controller_with_shared_gpio() {
    let h = clock();
    let model = ln8411_model::ModelConfig {
        inserted: Some(ln8411::Source::Wireless),
        ..ln8411_model::ModelConfig::default()
    };
    let mut b = Buses {
        primary: SimI2c::new(ModelConfig::default().bus()),
        aux: SimI2c::new(
            Pump::new(model)
                .bus()
                .with(WLC.addr, Radio::new(ra9530_model::ModelConfig::default())),
        ),
    };
    let (mut io, mut bank, mut router) = receiver(&h, &mut b.primary);
    let mut pins = bank.port(&mut io, None);
    let mut primary = Primary {
        router: &mut router,
        outputs: &mut pins,
        bypass: Bypass::External,
        protection: Some(GUARD),
    };
    let mut converter = ln8411::Controller::new(LN).unwrap();
    let mut dc = Converter {
        controller: &mut converter,
        ramp: Some(Ramp {
            floor_uv: 8_400_000,
            after: ms(200),
        }),
    };
    let mut c = Controller::new(TEST).unwrap();
    let mut buck = Projection {
        provider: &mut primary,
        bus: |b: &mut Buses| &mut b.primary,
    };
    let mut pump_port = Projection {
        provider: &mut dc,
        bus: |b: &mut Buses| &mut b.aux,
    };
    let mut radio = ra9530::Controller::new(WLC).unwrap();
    let mut path = Hardware::single(&mut b, &mut buck, &mut pump_port, Input::Wireless, None);
    h.run(path.start(&mut c, &h, Some(Input::Wireless)))
        .unwrap();
    assert_eq!(reg(&mut path.bus.primary, PMIC.addr, 0xed) & 1, 1);
    h.run(radio.start(&mut path.bus.aux, &h)).unwrap();
    h.run(radio.receive(&mut path.bus.aux, &h, RECEIVER))
        .unwrap();
    h.run(radio.negotiate(&mut path.bus.aux, &h, 15_000))
        .unwrap();
    let mut src = h
        .run(Supply::bind(
            &mut radio,
            &mut path.bus.aux,
            &h,
            USB.limits,
            Tables::new(RECEIVER.fod, &[]).unwrap(),
        ))
        .unwrap();
    let mut req = request(h.now(), Input::Wireless);
    req.reading = Some(observe(&mut path.bus.primary, &h));
    let goal = req.wireless.as_mut().unwrap();
    goal.fixed = src.fixed();
    goal.program.as_mut().unwrap().input_ua = 1_500_000;
    let mut supply = Projection {
        provider: &mut src,
        bus: |b: &mut Buses| &mut b.aux,
    };
    path.wireless = Some(&mut supply);
    let update = h.run(path.service(&mut c, &h, req)).unwrap();
    assert_eq!(
        update.point,
        Some(Point {
            uv: 8_480_000,
            ua: 1_500_000
        })
    );
    assert_eq!(reg(&mut path.bus.primary, CHG, 0xbc), 0x20);
    assert_eq!(reg(&mut path.bus.primary, PMIC.addr, 0xee) & 1, 1);
    req.intent = Intent::Release;
    for (index, expected) in [Some(8_440_000), Some(8_400_000), None]
        .into_iter()
        .enumerate()
    {
        h.advance(c.next().unwrap().since(h.now()));
        let raw = if index == 0 {
            1357
        } else if index == 1 {
            1350
        } else {
            1344
        };
        pump(&mut path.bus.aux).channels([960, raw, 0, raw, 3200, 3200, 0, 0, 66]);
        let update = h.run(path.service(&mut c, &h, req)).unwrap();
        assert_eq!(update.point.map(|p| p.uv), expected);
        if expected.is_none() {
            assert_eq!(update.route, Route::Off);
        }
    }
    assert_eq!(c.state(), State::Idle);
    let target = path.bus.aux.bus.target_mut::<Radio>(WLC.addr).unwrap();
    assert_eq!(target.word(ra9530::regs::VOUT_SET), 900);
    assert_eq!(reg(&mut path.bus.primary, PMIC.addr, 0xee) & 1, 0);
    assert_eq!(reg(&mut path.bus.primary, PMIC.addr, 0xed) & 1, 0);
    h.run(path.stop(&mut c, &h)).unwrap();
}

#[test]
fn control_futures_are_send() {
    fn size<T: Send>(name: &str, f: &T) {
        hw::testing::assert_send(f);
        println!("{name} {}", size_of_val(f));
    }
    let h = clock();
    let mut shared = SimI2c::new(partner(Reaction::Grant).bus());
    let mut tc = max77759::Controller::new(TCPC);
    h.run(tc.start(&mut shared, &h)).unwrap();
    h.run(tc.role(&mut shared, &h, Mode::Sink)).unwrap();
    h.run(tc.orient(&mut shared, &h, Orientation::Cc1)).unwrap();
    let mut link = Link {
        controller: &mut tc,
        line: Orientation::Cc1,
        cable: false,
        notify: |_| {},
    };
    let mut port = Port::new(config()).unwrap();
    let mut worker = port.worker(&mut link, &mut shared, &h);
    h.run(worker.attach(false, false, false)).unwrap();
    h.run(worker.discover(false)).unwrap();
    let fixed = worker.port().best_fixed(0).unwrap();
    h.run(worker.request(fixed)).unwrap();
    let mut pps = Pps::new(&mut port, &mut link, 3, fixed).unwrap();
    let mut router = Router::new(
        Charger::new(CHG),
        paths::Config::new(paths::Timeouts::LINUX),
    );
    let mut buck = Primary {
        router: &mut router,
        outputs: &mut (),
        bypass: Bypass::Internal,
        protection: None,
    };
    let mut converter = ln8411::Controller::new(LN).unwrap();
    let mut pump = Converter {
        controller: &mut converter,
        ramp: None,
    };
    let mut c = Controller::new(TEST).unwrap();
    let hal = hw::NopHal::new();
    let mut bus =
        exynos_usi::Controller::new(hw::testing::ZeroMmio, exynos_usi_model::I2C_CONFIG).unwrap();
    let mut path = Hardware::single(&mut bus, &mut buck, &mut pump, Input::Usb, Some(&mut pps));
    let req = request(h.now(), Input::Usb);

    size("start", &path.start(&mut c, &hal, None));
    size("service", &path.service(&mut c, &hal, req));
    size("thermal", &c.cooler(req).cool(&mut path, &hal, 1));
    size("recover", &path.recover(&mut c, &hal, Recovery::Unchanged));
    size("stop", &path.stop(&mut c, &hal));
}

#[test]
fn cop_warning_to_buck_and_recovery() {
    use max77779::{Source, irq::Causes};
    use max77779_model::intb;
    let h = clock();
    let mut b = SimI2c::new(ModelConfig::default().bus().with(
        LN.addr,
        Indexed::new(Pump::new(ln8411_model::ModelConfig::default())),
    ));
    let mut pmic = max77779::Controller::new(PMIC);
    h.run(pmic.start(&mut b, &h)).unwrap();
    let mut charger = Charger::new(CHG);
    h.run(charger.set_overcurrent(&mut b, &h, GUARD)).unwrap();
    let warn = Causes::COP_WARN;
    h.run(charger.mask(&mut b, &h, u16::MAX)).unwrap();
    h.run(charger.set_interrupts(&mut b, &h, warn, warn))
        .unwrap();
    let parent = Source::Charger.bit();
    h.run(pmic.unmask(&mut b, &h, parent)).unwrap();

    let mut buck = Primary {
        router: &mut Router::new(charger, paths::Config::new(paths::Timeouts::LINUX)),
        outputs: &mut (),
        bypass: Bypass::Internal,
        protection: Some(GUARD),
    };
    let mut dc = Converter {
        controller: &mut ln8411::Controller::new(LN).unwrap(),
        ramp: None,
    };
    let mut c = Controller::new(TEST).unwrap();
    let mut path = Hardware::single(&mut b, &mut buck, &mut dc, Input::Usb, None::<&mut Supply>);
    h.run(path.start(&mut c, &h, None)).unwrap();
    let mut req = request(h.now(), Input::Usb);
    let goal = req.usb.as_mut().unwrap();
    goal.program = None;
    goal.charge_ua = 2_200_000;
    req.reading = Some(observe(path.bus, &h));
    let u = h.run(path.service(&mut c, &h, req)).unwrap();
    assert_eq!(u.state, State::Buck);
    for (pulses, offset) in [(3, 100_000), (3, 200_000), (1, 0)] {
        for _ in 0..pulses {
            assert!(!intb(&mut path.bus.bus));
            let chip = &mut path.bus.bus.target_mut::<ByteBank>(CHG).unwrap().device;
            chip.current(4_800_000);
            chip.current(0);
            assert!(intb(&mut path.bus.bus));
            assert_eq!(h.run(pmic.pending(path.bus, &h)).unwrap(), parent);
            let router = &mut *path.primary.router;
            let flags = h
                .run(
                    router
                        .charger()
                        .interrupts(path.bus, &h, warn, Causes::INTERNAL),
                )
                .unwrap();
            assert_eq!(flags.nested, warn);
            c.warn(h.now(), flags.nested.0.count_ones()).unwrap();
            h.run(router.ack(path.bus, &h, flags.nested.0)).unwrap();
            h.run(pmic.ack(path.bus, &h, parent)).unwrap();
            assert!(!intb(&mut path.bus.bus));
        }
        h.advance(s(9));
        req.reading = Some(observe(path.bus, &h));
        let u = h.run(path.service(&mut c, &h, req)).unwrap();
        assert_eq!(c.backoff_ua(), offset);
        let Route::Charge(Input::Usb, load) = u.route else {
            panic!()
        };
        assert_eq!(load.charge_ua, 2_200_000 - offset);
        let raw = reg(path.bus, CHG, 0xbe) & 0x3f;
        assert_eq!(Some(raw), max77779::charger::current(load.charge_ua));
    }
    h.run(path.stop(&mut c, &h)).unwrap();
    h.run(pmic.stop(path.bus, &h)).unwrap();
}

#[test]
fn gauge_temperature_to_buck_registers() {
    use google_cpm::battery::{Config, Feedback, Mode, MultiStep, Table};
    let table = Table {
        temperatures_mc: &[5000, 30000, 45000],
        voltages_uv: &[4_150_000, 4_325_000],
        rates: &[100, 50, 60, 25],
        cycles: &[],
        topoff_ma: &[250, 400],
    };
    let mut pack = MultiStep::new(table, Config::LINUX, 2000, 0).unwrap();
    let h = clock();
    let mut bus = SimI2c::new(ModelConfig::default().bus().with(
        LN.addr,
        Indexed::new(Pump::new(ln8411_model::ModelConfig::default())),
    ));
    let mut gauge = Gauge::new(FG, Sense::new(200).unwrap(), Timeouts::LINUX);
    let mut charger = Charger::new(CHG);
    h.run(charger.set_overcurrent(&mut bus, &h, GUARD)).unwrap();
    let mut buck = Primary {
        router: &mut Router::new(charger, paths::Config::new(paths::Timeouts::LINUX)),
        outputs: &mut (),
        bypass: Bypass::Internal,
        protection: Some(GUARD),
    };
    let mut dc = Converter {
        controller: &mut ln8411::Controller::new(LN).unwrap(),
        ramp: None,
    };
    let mut c = Controller::new(TEST).unwrap();
    let mut path = Hardware::single(
        &mut bus,
        &mut buck,
        &mut dc,
        Input::Usb,
        None::<&mut Supply>,
    );
    h.run(path.start(&mut c, &h, None)).unwrap();
    for (degrees, raw, charge, uv, top) in [
        (25, 51_200, 2_000_000, 4_150_000, 250),
        (30, 51_200, 1_200_000, 4_150_000, 400),
        (45, 51_200, 0, 0, 0),
        (39, 53_760, 500_000, 4_325_000, 400),
        (25, 53_760, 1_000_000, 4_325_000, 250),
    ] {
        h.advance(s(5));
        let words = &mut path.bus.bus.target_mut::<WordBank>(FG).unwrap().device.reg;
        words[0x1a] = raw;
        words[0x1b] = degrees * 256;
        words[0x1c] = 10;
        let sample = h.run(gauge.sample(path.bus, &h)).unwrap();
        let mut req = request(h.now(), Input::Usb);
        req.usb.as_mut().unwrap().program = None;
        req.reading = Some(Reading {
            at: h.now(),
            pack: sample.pack().unwrap(),
        });
        let feedback = Feedback {
            mode: Mode::Fast,
            charger_mv: 0,
            direct: false,
        };
        let vote = pack.apply(&mut req, feedback).unwrap();
        if let Some(v) = vote {
            assert_eq!(v.topoff_ma, Some(top));
            h.run(path.primary.router.topoff(path.bus, &h, top, 600))
                .unwrap();
        }
        let update = h.run(path.service(&mut c, &h, req)).unwrap();
        if charge == 0 {
            assert_eq!(vote, None);
            assert_eq!(update.route, Route::Off);
            assert_eq!(reg(path.bus, CHG, 0xbc) & 0xf, 0);
            continue;
        }
        let Route::Charge(Input::Usb, load) = update.route else {
            panic!()
        };
        assert_eq!((load.charge_ua, load.float_uv), (charge, uv));
        assert_eq!(
            Some(reg(path.bus, CHG, 0xbe) & 0x3f),
            max77779::charger::current(charge)
        );
        assert_eq!(
            Some(reg(path.bus, CHG, 0xbf) & 0x3f),
            max77779::protection::topoff(top, 600)
        );
        assert_eq!(
            Some(reg(path.bus, CHG, 0xc0) & 0x3f),
            max77779::charger::voltage(uv)
        );
        if degrees == 30 {
            req.intent = Intent::Hold;
            req.usb.as_mut().unwrap().charge_ua = 0;
            let paused = h.run(path.service(&mut c, &h, req)).unwrap();
            assert_eq!(paused.reason, google_cpm::Reason::Paused);
            assert_eq!(
                paused.route,
                Route::System {
                    input: Input::Usb,
                    input_ua: load.input_ua,
                    float_uv: uv
                }
            );
            assert_eq!(reg(path.bus, CHG, 0xbc) & 0x3f, 4);
            assert_eq!(reg(path.bus, CHG, 0xc8) & 0x60, 0x20);
            h.run(path.primary.router.verify(path.bus, &h)).unwrap();
        }
    }
    h.run(path.stop(&mut c, &h)).unwrap();
}
