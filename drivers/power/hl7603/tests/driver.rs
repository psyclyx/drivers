//! Correction, setpoints, faults and cancellation.
use core::future::Future;
use hl7603::{
    Config, Controller, CurrentLimit, Error, Fault, Invalid, Output, Path, State, Switching,
    Unsupported, Variant, wire,
};
use hl7603_model::{Fault as Failure, Model, ModelConfig};
use hw::time::ms;
use i2c::{Addr, ErrorKind};
use i2c_model::{PauseAfter, SimI2c, TargetBus};
use proptest::prelude::*;
use sim::{DMA_BASE, FlatRegs, Sim};

const ADDR: Addr = Addr::new(0x75);
type S = Sim<FlatRegs>;
fn config() -> Config {
    Config {
        address: ADDR,
        output: Output::exact(3400).unwrap(),
        ceiling: Output::exact(3600).unwrap(),
        current: CurrentLimit::exact(5000).unwrap(),
        switching: Switching::ForcedPwm,
    }
}
fn setup(cfg: ModelConfig) -> (S, SimI2c, Controller) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(ADDR, Model::new(cfg))),
        Controller::new(config()).unwrap(),
    )
}
fn dev(b: &mut SimI2c) -> &mut Model {
    b.bus.target_mut(ADDR).unwrap()
}
fn run<T>(s: &S, f: impl Future<Output = T>) -> T {
    s.run_within(ms(1000), f).expect("virtual time bound")
}

#[test]
fn corrects_and_configures_both_variants() {
    for (id, variant) in [(0xb3, Variant::Hl7603), (0xb4, Variant::Hl7603A)] {
        let (s, mut b, mut c) = setup(ModelConfig {
            id,
            ..ModelConfig::default()
        });
        assert_eq!(run(&s, c.start(&mut b, &s)), Ok(variant));
        assert_eq!(
            dev(&mut b).writes(),
            [
                (wire::TEST_MODE, wire::OPEN),
                (wire::BOOST_CONTROL, 0x15),
                (wire::TEST_MODE, wire::CLOSE),
                (wire::VOUT, 11),
                (wire::ILIM, 2),
                (wire::CONFIG_1, 0x21)
            ]
        );
        assert_eq!(run(&s, c.status(&mut b, &s)), Ok(Path::Bypass));
        c.stop(&s);
        assert_eq!(c.state(), State::Stopped);
        assert_eq!(run(&s, c.status(&mut b, &s)), Err(Invalid::State.into()));
    }
}

#[test]
fn a_corrected_chip_never_enters_test_mode() {
    let (s, mut b, _) = setup(ModelConfig {
        boost: 0x15,
        ..ModelConfig::default()
    });
    let mut c = Controller::new(Config {
        switching: Switching::AutoPfm,
        ..config()
    })
    .unwrap();
    run(&s, c.start(&mut b, &s)).unwrap();
    let m = dev(&mut b);
    assert!(m.writes().iter().all(|w| w.0 != wire::TEST_MODE));
    assert_eq!(m.reg(wire::CONFIG_1), 0x68);
}

#[test]
fn a_failed_correction_is_an_error() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    dev(&mut b).inject(Failure::Discard(wire::BOOST_CONTROL, 1));
    run(&s, c.start(&mut b, &s)).unwrap();
    let (s, mut b, mut c) = setup(ModelConfig::default());
    dev(&mut b).inject(Failure::Discard(wire::BOOST_CONTROL, 2));
    assert_eq!(
        run(&s, c.start(&mut b, &s)),
        Err(Fault::Verify(wire::BOOST_CONTROL).into())
    );
    assert_eq!(dev(&mut b).reg(wire::TEST_MODE), 0);
    let (s, mut b, mut c) = setup(ModelConfig::default());
    dev(&mut b).inject(Failure::Stuck);
    assert_eq!(run(&s, c.start(&mut b, &s)), Err(Fault::TestMode.into()));
    let (s, mut b, mut c) = setup(ModelConfig::default());
    dev(&mut b).inject(Failure::Reject(wire::BOOST_CONTROL));
    assert_eq!(
        run(&s, c.start(&mut b, &s)),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(dev(&mut b).reg(wire::TEST_MODE), 0);
    assert_eq!(c.state(), State::Failed);
}

#[test]
fn setpoints_are_bounded_and_verified() {
    let high = Output::exact(3650).unwrap();
    assert!(
        Controller::new(Config {
            output: high,
            ..config()
        })
        .is_err()
    );
    assert!(
        Controller::new(Config {
            address: Addr::new(0),
            ..config()
        })
        .is_err()
    );
    let (s, mut b, mut c) = setup(ModelConfig::default());
    let ok = Output::exact(3600).unwrap();
    assert_eq!(
        run(&s, c.set_output(&mut b, &s, ok)),
        Err(Invalid::State.into())
    );
    run(&s, c.start(&mut b, &s)).unwrap();
    let count = b.transfers;
    assert_eq!(
        run(&s, c.set_output(&mut b, &s, high)),
        Err(Invalid::Output(3650).into())
    );
    assert_eq!(b.transfers, count);
    run(&s, c.set_output(&mut b, &s, ok)).unwrap();
    assert_eq!(dev(&mut b).reg(wire::VOUT), 15);
    dev(&mut b).inject(Failure::Discard(wire::VOUT, 1));
    assert_eq!(
        run(&s, c.set_output(&mut b, &s, Output::exact(2850).unwrap())),
        Err(Fault::Verify(wire::VOUT).into())
    );
    assert_eq!(c.state(), State::Failed);
    // A restart returns to the last accepted output.
    run(&s, c.start(&mut b, &s)).unwrap();
    assert_eq!(dev(&mut b).reg(wire::VOUT), 15);
}

#[test]
fn faults_unknown_chips_and_removal_are_reported() {
    let (s, mut b, mut c) = setup(ModelConfig::default());
    run(&s, c.start(&mut b, &s)).unwrap();
    for (raw, path) in [
        (0x10, Path::Boost),
        (0x02, Path::Fault(0x02)),
        (0xff, Path::Fault(0xff)),
    ] {
        dev(&mut b).inject(Failure::Status(raw));
        assert_eq!(run(&s, c.status(&mut b, &s)), Ok(path));
    }
    dev(&mut b).vanish();
    assert_eq!(
        run(&s, c.status(&mut b, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    b.vanish();
    let v = Output::exact(3000).unwrap();
    assert_eq!(run(&s, c.set_output(&mut b, &s, v)), Err(Error::Gone));
    assert_eq!(c.state(), State::Gone);
    let (s, mut b, mut c) = setup(ModelConfig {
        id: 0xb5,
        ..ModelConfig::default()
    });
    assert_eq!(
        run(&s, c.start(&mut b, &s)),
        Err(Unsupported::Identity(0xb5).into())
    );
    assert_eq!(dev(&mut b).writes(), []);
}

/// Drop `start` at every bus completion, then start again.
#[test]
fn restart_after_cancellation_closes_test_mode() {
    let mut cancelled = 0;
    for nth in 1..=20 {
        let (s, b, mut c) = setup(ModelConfig::default());
        let mut paused = PauseAfter::new(b, nth);
        let done = s.run_within(ms(100), c.start(&mut paused, &s));
        let mut b = paused.into_inner();
        if done.is_none() {
            cancelled += 1;
            assert_eq!(c.state(), State::Configuring);
            run(&s, c.start(&mut b, &s)).unwrap();
        }
        let model = dev(&mut b);
        assert_eq!(model.reg(wire::TEST_MODE), 0, "after {nth}");
        assert_eq!(model.reg(wire::BOOST_CONTROL), 0x15);
        assert_eq!((model.reg(wire::VOUT), model.reg(wire::ILIM)), (11, 2));
    }
    assert!(cancelled >= 13, "{cancelled}");
}

proptest! {
    #[test]
    fn codes_match_a_table(mv in any::<u16>(), ma in any::<u16>()) {
        let want = (0u8..32).find(|c| 2850 + u32::from(*c) * 50 == u32::from(mv));
        prop_assert_eq!(Output::exact(mv).ok().map(Output::code), want);
        let want = (0u8..10).find(|c| 4000 + u32::from(*c) * 500 == u32::from(ma));
        prop_assert_eq!(CurrentLimit::exact(ma).ok().map(CurrentLimit::code), want);
    }
}
