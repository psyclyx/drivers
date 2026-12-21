//! One-wire, I²C, faults, recovery and GPIO release.
use hw::time::{ms, us};
use i2c_model::{Indexed, SimI2c, TargetBus};
use proptest::prelude::*;
use sia8109::{
    Boost, Controller, Error, Fault, Invalid, Mode, Pins, Scene, State, Unsupported, wire,
};
use sia8109_model::{Amplifier, CONFIG, Fault as Inject, ModelConfig, Outputs, SHARED};
use sim::{DMA_BASE, FlatRegs, Sim};
fn setup(id: u8) -> (Sim<FlatRegs>, SimI2c, Outputs, Controller) {
    let target = Indexed::new(Amplifier::new(ModelConfig { id }));
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(CONFIG.addr, target)),
        Outputs::default(),
        Controller::new(CONFIG).unwrap(),
    )
}
fn amp(bus: &mut SimI2c) -> &mut Amplifier {
    &mut bus
        .bus
        .target_mut::<Indexed<Amplifier>>(CONFIG.addr)
        .unwrap()
        .device
}
#[test]
fn speaker_and_receiver() {
    let (s, mut bus, mut gpio, mut c) = setup(9);
    let mode = Mode::new(3).unwrap();
    assert_eq!(
        s.run(c.boost(&mut bus, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    s.run(c.start(&mut gpio, &mut bus, &s, SHARED, mode, Scene::Voice))
        .unwrap();
    assert_eq!(c.state(), State::Running);
    assert_eq!(
        gpio.trace,
        [
            (0, false),
            (0, true),
            (0, false),
            (0, true),
            (0, false),
            (0, true)
        ]
    );
    assert_eq!(
        amp(&mut bus).regs,
        [7, 128, 204, 25, 38, 10, 2, 40, 5, 138, 0, 16, 0, 0]
    );
    assert_eq!(amp(&mut bus).writes.last(), Some(&(11, 16)));
    s.run(c.set_boost(&mut bus, &s, Boost::V6_5)).unwrap();
    assert_eq!(s.run(c.boost(&mut bus, &s)), Ok(Boost::V6_5));
    s.run(c.stop(&mut gpio, &s, SHARED)).unwrap();
    assert!(!gpio.levels[0]);
    let cfg = sia8109::Config {
        xfilter: false,
        ..CONFIG
    };
    let mut c = Controller::new(cfg).unwrap();
    s.run(c.start(&mut gpio, &mut bus, &s, SHARED, mode, Scene::Receiver))
        .unwrap();
    assert_eq!(
        amp(&mut bus).regs,
        [6, 255, 206, 9, 38, 10, 2, 40, 3, 80, 0, 0, 0, 0]
    );
    assert_eq!(s.run(c.boost(&mut bus, &s)), Ok(Boost::Receiver));
    c.detach(&s);
    assert_eq!(c.state(), State::Stopped);
}
#[test]
fn wrong_identity_or_vanished() {
    for (id, error) in [
        (8, Error::Unsupported(Unsupported::Id(8))),
        (0xff, Error::Gone),
    ] {
        let (s, mut bus, mut gpio, mut c) = setup(id);
        assert_eq!(
            s.run(c.start(
                &mut gpio,
                &mut bus,
                &s,
                SHARED,
                Mode::new(1).unwrap(),
                Scene::Playback
            )),
            Err(error)
        );
        assert!(!gpio.levels[0]);
        assert_eq!(c.state(), State::Failed);
        assert_eq!(amp(&mut bus).writes, []);
    }
    let (s, mut bus, _, mut c) = setup(9);
    bus.vanish();
    assert_eq!(
        s.run(c.configure(&mut bus, &s, Scene::Playback)),
        Err(Error::Gone)
    );
}
#[test]
fn recover_after_fault() {
    for fault in [Inject::Ignore(1), Inject::Nak(3)] {
        let (s, mut bus, mut gpio, mut c) = setup(9);
        amp(&mut bus).inject(fault);
        let mode = Mode::new(2).unwrap();
        let e = s
            .run(c.start(&mut gpio, &mut bus, &s, SHARED, mode, Scene::Playback))
            .unwrap_err();
        assert!(matches!(
            e,
            Error::Device(Fault::Readback(1) | Fault::Bus(_))
        ));
        assert_eq!(c.state(), State::Failed);
        assert!(!gpio.levels[0]);
        s.run(c.start(&mut gpio, &mut bus, &s, SHARED, mode, Scene::Playback))
            .unwrap();
        amp(&mut bus).inject(Inject::Ignore(wire::BOOST_CFG));
        assert_eq!(
            s.run(c.set_boost(&mut bus, &s, Boost::V7)),
            Err(Error::Device(Fault::Readback(2)))
        );
        assert_eq!(c.state(), State::Failed);
    }
}
#[test]
fn separate_enable_polarity_and_fault() {
    let (s, mut bus, mut gpio, mut c) = setup(9);
    let pins = Pins {
        owi: SHARED.owi,
        enable: Some(gpio::Line {
            pin: 1,
            active_low: true,
        }),
    };
    let mode = Mode::new(2).unwrap();
    gpio.reject = Some(2);
    assert_eq!(
        s.run(c.start(&mut gpio, &mut bus, &s, pins, mode, Scene::Playback)),
        Err(Error::Device(Fault::Gpio))
    );
    assert!(gpio.levels[1]);
    s.run(c.power_up(&mut gpio, &s, pins, mode)).unwrap();
    assert_eq!(c.state(), State::Ready);
    assert_eq!(gpio.levels, [true, false]);
    s.run(c.stop(&mut gpio, &s, pins)).unwrap();
    assert!(gpio.levels[1]);
}
#[test]
fn timing() {
    let (s, _, mut gpio, mut c) = setup(9);
    let t0 = s.now();
    let early = probe::FaultyHal::new(&s).early_sleeps(2);
    s.run(c.power_up(&mut gpio, &early, SHARED, Mode::new(5).unwrap()))
        .unwrap();
    assert!(s.now().since(t0) >= ms(46) + us(8));
    let mut cfg = CONFIG;
    cfg.timeouts.half = cfg.timeouts.max_gap;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Config))
    ));
    cfg = CONFIG;
    cfg.retries.attempts = 0;
    assert!(Controller::new(cfg).is_err());
}
#[test]
fn late_edge_restarts_entire_train() {
    let (s, _, mut gpio, _) = setup(9);
    for attempts in 1..=2 {
        let mut cfg = CONFIG;
        cfg.retries.attempts = attempts;
        let mut c = Controller::new(cfg).unwrap();
        let late = probe::FaultyHal::new(&s).jump(9, ms(1));
        let result = s.run(c.power_up(&mut gpio, &late, SHARED, Mode::new(4).unwrap()));
        if attempts == 1 {
            assert_eq!(result, Err(Error::Device(Fault::Timing)));
            assert!(!gpio.levels[0]);
        } else {
            result.unwrap();
            assert!(gpio.levels[0]);
        }
    }
}
proptest! {
    #[test]
    fn codes(byte in any::<u8>(),n in any::<u8>()){
        let selected=Boost::decode(byte);
        prop_assert_eq!(selected.map(|v|v as u8),[198,200,204,206].into_iter().find(|v|*v==byte));
        prop_assert_eq!(Mode::new(n).map(Mode::edges),(1..=16).contains(&n).then(||2*n-1));
    }
    #[test]
    fn train(n in 1..=16u8,index in 0..3usize){
        let(s,mut bus,mut gpio,mut c)=setup(9);
        let scene=[Scene::Voice,Scene::Playback,Scene::Receiver][index];
        s.run(c.start(&mut gpio,&mut bus,&s,SHARED,Mode::new(n).unwrap(),scene)).unwrap();
        prop_assert_eq!(gpio.trace.len(),2*usize::from(n));
        for pair in gpio.trace.as_chunks::<2>().0{prop_assert_eq!(pair,&[(0,false),(0,true)]);}
        let message=scene.message();
        prop_assert_eq!(message[0],0);
        prop_assert_eq!(message[3],if index==2{206}else{204});
    }
}
#[test]
fn send() {
    let hal = hw::NopHal::new();
    let mut bus = qcom_geni::Controller::new(
        hw::testing::PresetMmio(&[
            (qcom_geni::regs::GENI_FW_REVISION_RO.offset, 0x300),
            (qcom_geni::regs::SE_HW_PARAM_0.offset, 0x2010_0000),
            (qcom_geni::regs::SE_HW_PARAM_1.offset, 0x2010_0000),
        ]),
        qcom_geni::Config::holi(qcom_geni::Protocol::I2c { hz: 400_000 }, 19_200_000),
    )
    .unwrap();

    let mut gpio = Outputs::default();
    let mut c = Controller::new(CONFIG).unwrap();
    let m = Mode::new(1).unwrap();
    {
        let f = c.power_up(&mut gpio, &hal, SHARED, m);
        hw::testing::assert_send(&f);
        println!("power_up {}", size_of_val(&f));
    }
    {
        let f = c.start(&mut gpio, &mut bus, &hal, SHARED, m, Scene::Voice);
        hw::testing::assert_send(&f);
        println!("start {}", size_of_val(&f));
    }
    {
        let f = c.configure(&mut bus, &hal, Scene::Voice);
        hw::testing::assert_send(&f);
        println!("configure {}", size_of_val(&f));
    }
    {
        let f = c.set_boost(&mut bus, &hal, Boost::V7);
        hw::testing::assert_send(&f);
        println!("boost {}", size_of_val(&f));
    }
    {
        let f = c.verify(&mut bus, &hal);
        hw::testing::assert_send(&f);
        println!("verify {}", size_of_val(&f));
    }
    {
        let f = c.stop(&mut gpio, &hal, SHARED);
        hw::testing::assert_send(&f);
        println!("stop {}", size_of_val(&f));
    }
}

#[test]
fn initial_boost_is_applied_before_the_filter() {
    let (s, mut bus, mut gpio, mut c) = setup(9);
    let p = Scene::Voice.with_boost(Boost::V6_5);
    s.run(c.start(&mut gpio, &mut bus, &s, SHARED, Mode::new(7).unwrap(), p))
        .unwrap();
    assert_eq!(c.profile(), Some(p));
    let writes = &amp(&mut bus).writes;
    assert_eq!(writes.len(), 15);
    assert_eq!(writes[2], (wire::BOOST_CFG, 0xc6));
    assert_eq!(writes[14], (wire::EXCUR_CTRL_2, wire::XFILTER));
    s.run(c.verify(&mut bus, &s)).unwrap();
    assert_eq!(amp(&mut bus).writes.len(), 15);
    s.run(c.set_boost(&mut bus, &s, Boost::V7)).unwrap();
    s.run(c.verify(&mut bus, &s)).unwrap();
    assert_eq!(c.profile(), Some(Scene::Voice.with_boost(Boost::V7)));
    s.run(c.stop(&mut gpio, &s, SHARED)).unwrap();
    assert_eq!(c.profile(), None);
}

#[test]
fn retention_check_catches_drift_at_every_register() {
    let (s, mut bus, _, mut c) = setup(9);
    assert_eq!(
        s.run(c.verify(&mut bus, &s)),
        Err(Error::Invalid(Invalid::State))
    );
    for reg in 0u8..14 {
        s.run(c.configure(&mut bus, &s, Scene::Receiver)).unwrap();
        assert_eq!(c.profile().unwrap().boost, Boost::Receiver);
        amp(&mut bus).regs[usize::from(reg)] ^= 1;
        let writes = amp(&mut bus).writes.len();
        assert_eq!(
            s.run(c.verify(&mut bus, &s)),
            Err(Error::Device(Fault::Readback(reg)))
        );
        assert_eq!(amp(&mut bus).writes.len(), writes);
        assert_eq!(c.state(), State::Failed);
        assert!(c.profile().is_none());
    }
}
proptest! {
    #[test]
    fn exact_image(scene in 0..3usize,boost in 0..4usize,filter in any::<bool>()){
        let s=[Scene::Voice,Scene::Playback,Scene::Receiver][scene];
        let p=s.with_boost([Boost::V8_5,Boost::V7,Boost::V6_5,Boost::Receiver][boost]);
        let mut regs:[u8;14]=p.message()[1..].try_into().unwrap();
        if filter{regs[11]|=16;}
        prop_assert_eq!(p.mismatch(filter,&regs),None);
        prop_assert_eq!(p.mismatch(!filter,&regs),Some(11));
        prop_assert_eq!(sia8109::Profile::from(s).message(),s.message());
    }
}

#[test]
fn readback_after_previous_edge_counts_toward_next_gap() {
    use gpio::{Gpio, output::Checked};
    struct Slow<'a> {
        out: Outputs,
        time: &'a Sim<FlatRegs>,
    }
    impl Gpio for Slow<'_> {
        type Pin = u8;
        type Error = hw::Kind;
        fn get(&self, pin: u8) -> Result<bool, hw::Kind> {
            if self.out.trace.len() == 2 {
                self.time.advance(
                    CONFIG
                        .timeouts
                        .max_gap
                        .checked_sub(CONFIG.timeouts.half)
                        .unwrap(),
                );
            }
            self.out.get(pin)
        }
        fn set(&mut self, pin: u8, value: bool) -> Result<(), hw::Kind> {
            self.out.set(pin, value)
        }
    }
    for attempts in 1..=2 {
        let (s, _, out, _) = setup(9);
        let mut cfg = CONFIG;
        cfg.retries.attempts = attempts;
        let mut c = Controller::new(cfg).unwrap();
        let mut g = Slow { out, time: &s };
        let result = s.run(c.power_up(&mut Checked(&mut g), &s, SHARED, Mode::new(3).unwrap()));
        assert_eq!(
            &g.out.trace[..4],
            &[(0, false), (0, true), (0, false), (0, false)]
        );
        if attempts == 1 {
            assert_eq!(result, Err(Error::Device(Fault::Timing)));
            assert!(!g.out.levels[0]);
        } else {
            result.unwrap();
            assert_eq!(
                &g.out.trace[4..],
                &[
                    (0, false),
                    (0, true),
                    (0, false),
                    (0, true),
                    (0, false),
                    (0, true)
                ]
            );
            assert!(g.out.levels[0]);
        }
    }
}
