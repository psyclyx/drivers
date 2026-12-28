//! Bring-up, ranging, calibration, thresholds, errors and recovery.
use core::future::Future;
use gpio::{Gpio, Line};
use hw::{
    Bound, Instant,
    time::{ms, us},
};
use i2c::{Addr, ErrorKind};
use i2c_model::{SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use tof8806::{
    Calibration, Config, Controller, Error, Fault, Invalid, Measure, State, Thresholds,
    Unsupported, Wait, wire,
};
use tof8806_model::{Fault as Failure, MEASURED, ModelConfig, TofModel};

const ADDR: Addr = Addr::new(0x41);
const FRAME: Bound = Bound::new(ms(300), ms(5));
type S = Sim<FlatRegs>;

fn setup(model: ModelConfig, tune: impl FnOnce(&mut Config)) -> (S, SimI2c, Controller) {
    let bus = SimI2c::new(TargetBus::new().with(ADDR, TofModel::new(model)));
    let mut cfg = Config::new(ADDR);
    tune(&mut cfg);
    let c = Controller::new(cfg).unwrap();
    (Sim::new(FlatRegs::new(0), DMA_BASE), bus, c)
}
fn target(bus: &mut SimI2c) -> &mut TofModel {
    bus.bus.target_mut(ADDR).unwrap()
}
fn go<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(20_000), f).expect("bounded")
}

#[test]
fn ranges_and_corrects_the_oscillator() {
    for drift_ppm in [0, 30_000, -45_000] {
        let model = ModelConfig {
            drift_ppm,
            distance_mm: 2000,
            ..ModelConfig::default()
        };
        let (s, mut bus, mut c) = setup(model, |_| {});
        let info = go(&s, c.start(&mut bus, &s)).unwrap();
        assert_eq!((info.serial, info.version), (0x1234_5678, [4, 1, 0]));
        assert_eq!(info.revision, 1);
        go(&s, c.measure(&mut bus, &s)).unwrap();
        assert_eq!(c.state(), State::Measuring);
        let first = go(&s, c.wait_frame(&mut bus, &s, FRAME)).unwrap();
        assert_eq!((first.number, first.reliability), (1, 40));
        assert_eq!((first.crosstalk, first.temperature), (77, 25));
        let second = go(&s, c.wait_frame(&mut bus, &s, FRAME)).unwrap();
        assert_eq!(second.number, 2);
        // Polling every 5 ms blurs the host side of the pair.
        assert!(
            second.distance_mm.abs_diff(2000) < 160,
            "{drift_ppm}: {second:?}"
        );
        go(&s, c.stop(&mut bus, &s)).unwrap();
        let t = target(&mut bus);
        assert!(!t.measuring());
        assert_eq!(
            t.commands(),
            [wire::CMD_SERIAL, wire::CMD_MEASURE, wire::CMD_STOP]
        );
        assert_eq!(t.raw()[usize::from(wire::ENABLE)], 0);
        assert_eq!(c.state(), State::Stopped);
    }
}

#[test]
fn the_state_record_travels_to_the_next_measurement() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |cfg| {
        cfg.measure = Measure {
            period_ms: 0,
            ..Measure::LINUX
        };
        cfg.calibration = Calibration::from_bytes(MEASURED).unwrap();
    });
    go(&s, c.start(&mut bus, &s)).unwrap();
    go(&s, c.measure(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).loads()[..14], MEASURED);
    assert_eq!(
        target(&mut bus).loads()[14..],
        [2, 60, 0, 0, 127, 127, 0, 0, 0, 0, 0]
    );
    let f = go(&s, c.wait_frame(&mut bus, &s, FRAME)).unwrap();
    // A single measurement ends by itself.
    assert_eq!(c.state(), State::Ready);
    go(&s, c.measure(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).loads()[14..], f.state);
}

#[test]
fn calibration_is_returned_and_used() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |_| {});
    go(&s, c.start(&mut bus, &s)).unwrap();
    let cal = go(&s, c.calibrate(&mut bus, &s, 40_960)).unwrap();
    assert_eq!(cal.bytes(), &MEASURED);
    assert_eq!(cal.crosstalk(), 0x5314);
    go(&s, c.measure(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).loads()[..14], MEASURED);
    // The configured iterations are back.
    assert_eq!(target(&mut bus).raw()[0x0e..0x10], 900u16.to_le_bytes());
}

#[test]
fn thresholds_and_the_interrupt_line() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |cfg| cfg.interrupt = true);
    go(&s, c.start(&mut bus, &s)).unwrap();
    let want = Thresholds {
        persistence: 3,
        low_mm: 100,
        high_mm: 2500,
    };
    assert_eq!(go(&s, c.thresholds(&mut bus, &s, Some(want))), Ok(want));
    assert_eq!(go(&s, c.thresholds(&mut bus, &s, None)), Ok(want));
    let bad = Thresholds {
        low_mm: 2501,
        ..want
    };
    assert_eq!(
        go(&s, c.thresholds(&mut bus, &s, Some(bad))),
        Err(Invalid::Thresholds.into())
    );
    assert_eq!(target(&mut bus).raw()[usize::from(wire::INT_ENABLE)], 1);
}

#[test]
fn a_polled_board_keeps_the_line_quiet() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |_| {});
    go(&s, c.start(&mut bus, &s)).unwrap();
    go(&s, c.measure(&mut bus, &s)).unwrap();
    assert_eq!(go(&s, c.service(&mut bus, &s)), Ok(None));
    assert_eq!(target(&mut bus).raw()[usize::from(wire::INT_ENABLE)], 0);
}

#[test]
fn another_chip_is_refused() {
    // linux: TOF8801_CHIP_ID.
    let model = ModelConfig {
        id: 0x07,
        ..ModelConfig::default()
    };
    let (s, mut bus, mut c) = setup(model, |_| {});
    assert_eq!(
        go(&s, c.start(&mut bus, &s)),
        Err(Unsupported::Identity(7).into())
    );
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn waits_are_bounded_and_recoverable() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |_| {});
    target(&mut bus).inject(Some(Failure::Asleep));
    let e = go(&s, c.start(&mut bus, &s)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::CpuReady,
                ..
            }
        ),
        "{e:?}"
    );
    target(&mut bus).inject(None);
    go(&s, c.start(&mut bus, &s)).unwrap();

    target(&mut bus).inject(Some(Failure::Refuse(wire::CMD_MEASURE)));
    assert_eq!(
        go(&s, c.measure(&mut bus, &s)),
        Err(Fault::Application(0x0f).into())
    );
    target(&mut bus).inject(None);
    go(&s, c.start(&mut bus, &s)).unwrap();
    target(&mut bus).inject(Some(Failure::Ignore(wire::CMD_SERIAL)));
    let e = go(&s, c.start(&mut bus, &s)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Command,
                ..
            }
        ),
        "{e:?}"
    );

    target(&mut bus).inject(Some(Failure::Dark));
    go(&s, c.start(&mut bus, &s)).unwrap();
    let e = go(&s, c.calibrate(&mut bus, &s, 900)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Calibration,
                ..
            }
        ),
        "{e:?}"
    );
    go(&s, c.start(&mut bus, &s)).unwrap();
    go(&s, c.measure(&mut bus, &s)).unwrap();
    let e = go(&s, c.wait_frame(&mut bus, &s, FRAME)).unwrap_err();
    assert!(
        matches!(
            e,
            Error::Timeout {
                waiting_for: Wait::Frame,
                ..
            }
        ),
        "{e:?}"
    );
    // The measurement goes on.
    assert_eq!(c.state(), State::Measuring);
    target(&mut bus).inject(Some(Failure::Content(0x47)));
    assert_eq!(
        go(&s, c.wait_frame(&mut bus, &s, FRAME)),
        Err(Fault::Content(0x47).into())
    );
    go(&s, c.stop(&mut bus, &s)).unwrap();
    assert!(!target(&mut bus).measuring());
}

#[test]
fn a_dropped_measurement_is_stopped_by_the_next_start() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |_| {});
    go(&s, c.start(&mut bus, &s)).unwrap();
    // Too short for the acknowledge, the command is out.
    assert!(s.run_within(us(50), c.measure(&mut bus, &s)).is_none());
    assert_eq!(c.state(), State::Programming);
    assert_eq!(go(&s, c.measure(&mut bus, &s)), Err(Invalid::State.into()));
    go(&s, c.start(&mut bus, &s)).unwrap();
    let t = target(&mut bus);
    assert!(!t.measuring());
    let stops: Vec<_> = t.commands().iter().filter(|c| **c == 0xff).collect();
    assert_eq!(stops.len(), 1);
}

struct Enable(bool, bool);
impl Gpio for Enable {
    type Pin = ();
    type Error = ();
    fn get(&self, (): ()) -> Result<bool, ()> {
        Ok(self.0)
    }
    fn set(&mut self, (): (), high: bool) -> Result<(), ()> {
        if self.1 {
            return Err(());
        }
        self.0 = high;
        Ok(())
    }
}
const EN: Line<()> = Line {
    pin: (),
    active_low: false,
};

#[test]
fn the_enable_line_follows_success_and_failure() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), |_| {});
    let mut g = Enable(false, false);
    go(&s, c.power_on(&mut bus, &s, &mut g, EN)).unwrap();
    assert!(g.0 && s.now() >= Instant::ZERO + ms(30));
    c.cut_power(&s, &mut g, EN).unwrap();
    assert!(!g.0);
    assert_eq!(c.state(), State::Stopped);

    target(&mut bus).vanish();
    let e = go(&s, c.power_on(&mut bus, &s, &mut g, EN)).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::Bus(ErrorKind::NoAck))),
        "{e:?}"
    );
    assert!(!g.0);
    g.1 = true;
    assert_eq!(
        go(&s, c.power_on(&mut bus, &s, &mut g, EN)),
        Err(Fault::Gpio.into())
    );
}

#[test]
fn configuration_is_checked_without_the_bus() {
    let period = |ms| {
        let mut cfg = Config::new(ADDR);
        cfg.measure.period_ms = ms;
        Controller::new(cfg).map(|_| ())
    };
    assert_eq!(period(4), Err(Invalid::Period(4).into()));
    assert_eq!(period(202), Err(Invalid::Period(202).into()));
    assert_eq!(period(5), Ok(()));
    let mut cfg = Config::new(Addr::new(0x03));
    assert!(Controller::new(cfg).is_err());
    cfg = Config::new(ADDR);
    cfg.measure.dead_time = 8;
    assert!(matches!(
        Controller::new(cfg),
        Err(Error::Invalid(Invalid::Field))
    ));
}
