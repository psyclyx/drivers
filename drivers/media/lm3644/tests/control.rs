//! Output programming, independent budgets, external commands and faults.
use gpio::{Gpio, Line};
use hw::{
    Bound, Diag, Instant, Sleep,
    time::{ms, us},
};
use i2c::{Adapter, Addr, Buf, ErrorKind, Func, I2c, Msg};
use i2c_model::{SimI2c, TargetBus};
use lm3644::{
    Budget, Config, Controller, Error, Fault, Flags, Input, Invalid, Limits, Monitor, Request,
    Settings, State, Strobe, TempPin, Unsupported, Variant, Wait, wire,
};
use lm3644_model::{Fault as Failure, FlashModel, ModelConfig, Output};
use sim::{DMA_BASE, FlatRegs, Sim};

const ADDR: Addr = Addr::new(0x62);
const LIMITS: Limits = Limits {
    flash: Budget {
        channel_ua: [650_000, 450_000],
        total_ua: 820_000,
    },
    torch: Budget {
        channel_ua: [100_000, 120_000],
        total_ua: 165_000,
    },
    timeout_ms: 400,
};
const TORCH: Request = Request::Torch {
    ua: [0, 94_000],
    external: false,
};
const TIME: Bound = Bound::new(ms(500), ms(5));
type S = Sim<FlatRegs>;
fn pulse(strobe: Strobe, timeout_ms: u16) -> Request {
    Request::Flash {
        ua: [200_000, 300_000],
        timeout_ms,
        strobe,
    }
}
fn setup(model: ModelConfig, settings: Settings) -> (S, SimI2c, Controller) {
    let bus = SimI2c::new(TargetBus::new().with(ADDR, FlashModel::new(model)));
    let mut cfg = Config::new(ADDR, LIMITS);
    cfg.settings = settings;
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        bus,
        Controller::new(cfg).unwrap(),
    )
}
fn target(bus: &mut SimI2c) -> &mut FlashModel {
    bus.bus.target_mut(ADDR).unwrap()
}

#[test]
fn torch_uses_only_selected_channels_and_programs_enable_last() {
    for (id, part, expected) in [(2, Variant::Base, 66), (4, Variant::Tt, 32)] {
        let (s, mut bus, mut c) = setup(
            ModelConfig {
                id,
                ..ModelConfig::default()
            },
            Settings::default(),
        );
        assert_eq!(s.run(c.start(&mut bus, &s)), Ok(part));
        let p = s.run(c.apply(&mut bus, &s, TORCH)).unwrap();
        assert_eq!(p.enable, 0x0a);
        assert_eq!(p.torch, [0, expected]);
        assert_eq!(target(&mut bus).codes(), [None, Some(expected)]);
        assert_eq!(
            target(&mut bus).writes().last(),
            Some(&(wire::ENABLE, 0x0a))
        );
        assert_eq!(
            s.run(c.apply(&mut bus, &s, TORCH)),
            Err(Invalid::State.into())
        );
        s.advance(ms(500));
        assert_eq!(s.run(c.status(&mut bus, &s)).unwrap().flags, Flags::NONE);
        assert_eq!(target(&mut bus).output(), Output::Torch);
        s.run(c.off(&mut bus, &s)).unwrap();
        assert_eq!(target(&mut bus).output(), Output::Off);
        s.run(c.stop(&mut bus, &s)).unwrap();
        assert_eq!(c.state(), State::Stopped);
    }
}

#[test]
fn pulse_times_out_in_hardware_on_both_variants() {
    for (id, duration, raw) in [(2, 150, 10), (4, 400, 9)] {
        let (s, mut bus, mut c) = setup(
            ModelConfig {
                id,
                ..ModelConfig::default()
            },
            Settings::default(),
        );
        s.run(c.start(&mut bus, &s)).unwrap();
        let p = s
            .run(c.apply(&mut bus, &s, pulse(Strobe::Software, duration)))
            .unwrap();
        assert_eq!(p.enable, 0x0f);
        assert_eq!(p.timing, 0x10 | raw);
        assert_eq!(p.flash, [16, 24]);
        assert_eq!(target(&mut bus).codes(), [Some(16), Some(24)]);
        let report = s.run(c.wait_flash(&mut bus, &s, TIME)).unwrap();
        assert_eq!(report.flags, Flags::TIMEOUT);
        assert_eq!(s.now(), Instant::ZERO + ms(u64::from(duration)));
        assert_eq!(c.state(), State::Standby);
        assert_eq!(target(&mut bus).raw()[1], 0);
        assert_eq!(c.take_flags(), Flags::TIMEOUT);
        assert_eq!(c.take_flags(), Flags::NONE);
    }
}

#[test]
fn electrical_budgets_reject_instead_of_silently_enabling() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), Settings::default());
    s.run(c.start(&mut bus, &s)).unwrap();
    let before = bus.transfers;
    let torch = |ua| Request::Torch {
        ua,
        external: false,
    };
    for bad in [
        torch([0, 0]),
        torch([400, 0]),
        torch([0, 120_001]),
        torch([95_000, 95_000]),
        torch([u32::MAX; 2]),
        pulse(Strobe::Software, 9),
        pulse(Strobe::Edge, 120),
        Request::Flash {
            ua: [500_000, 400_000],
            timeout_ms: 50,
            strobe: Strobe::Level,
        },
    ] {
        assert!(matches!(
            s.run(c.apply(&mut bus, &s, bad)),
            Err(Error::Invalid(_))
        ));
    }
    assert_eq!(bus.transfers, before);
    assert_eq!(target(&mut bus).output(), Output::Off);
    let (s, mut bus, mut c) = setup(
        ModelConfig {
            id: 4,
            ..ModelConfig::default()
        },
        Settings::default(),
    );
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(c.apply(&mut bus, &s, pulse(Strobe::Software, 600))),
        Err(Invalid::Duration(600).into())
    );
}

#[test]
fn external_edge_and_level_strobe_have_different_release_behavior() {
    for trigger in [Strobe::Level, Strobe::Edge] {
        let (s, mut bus, mut c) = setup(ModelConfig::default(), Settings::default());
        s.run(c.start(&mut bus, &s)).unwrap();
        let p = s.run(c.apply(&mut bus, &s, pulse(trigger, 20))).unwrap();
        assert_eq!(p.enable, if trigger == Strobe::Edge { 0x63 } else { 0x23 });
        assert_eq!(c.state(), State::Armed);
        assert_eq!(target(&mut bus).output(), Output::Off);
        target(&mut bus).strobe(true, s.now());
        assert_eq!(target(&mut bus).output(), Output::Flash);
        s.advance(ms(3));
        target(&mut bus).strobe(false, s.now());
        assert_eq!(
            target(&mut bus).output(),
            if trigger == Strobe::Edge {
                Output::Flash
            } else {
                Output::Off
            }
        );
        s.advance(ms(20));
        let r = s.run(c.status(&mut bus, &s)).unwrap();
        assert_eq!(r.flags.contains(Flags::TIMEOUT), trigger == Strobe::Edge);
        assert_eq!(c.state(), State::Armed);
        s.run(c.off(&mut bus, &s)).unwrap();
        target(&mut bus).strobe(true, s.now());
        assert_eq!(target(&mut bus).output(), Output::Off);
    }
}

#[test]
fn thermistor_and_external_torch_cannot_share_the_pin() {
    let external = Request::Torch {
        ua: [12_000, 0],
        external: true,
    };
    let mut cfg = Settings {
        pin: TempPin::Thermistor { threshold_mv: 500 },
        input: Input {
            monitor: Monitor::Track,
            threshold_mv: 3300,
            hysteresis: true,
            uvlo: true,
        },
        fast_boost: true,
        low_limit: true,
        ..Settings::default()
    };
    let (s, mut bus, mut c) = setup(ModelConfig::default(), cfg);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).raw()[2], 0x67);
    assert_eq!(target(&mut bus).raw()[7], 0x0a);
    assert_eq!(target(&mut bus).raw()[9], 0x37);
    assert_eq!(
        s.run(c.apply(&mut bus, &s, external)),
        Err(Unsupported::Thermistor.into())
    );
    let plan = s.run(c.apply(&mut bus, &s, TORCH)).unwrap();
    assert_eq!(plan.enable, 0x1a);
    s.run(c.stop(&mut bus, &s)).unwrap();
    cfg.pin = TempPin::Torch { active_low: true };
    let (s, mut bus, mut c) = setup(ModelConfig::default(), cfg);
    s.run(c.start(&mut bus, &s)).unwrap();
    target(&mut bus).torch(true);
    s.run(c.apply(&mut bus, &s, external)).unwrap();
    assert_eq!(target(&mut bus).output(), Output::Off);
    target(&mut bus).torch(false);
    assert_eq!(target(&mut bus).output(), Output::Torch);
    target(&mut bus).torch(true);
    assert_eq!(target(&mut bus).output(), Output::Off);
}

#[test]
fn tx_fallback_is_reprogrammed_and_cannot_exceed_the_flash() {
    let settings = Settings {
        tx_ua: Some([25_000, 35_000]),
        ..Settings::default()
    };
    let (s, mut bus, mut c) = setup(ModelConfig::default(), settings);
    s.run(c.start(&mut bus, &s)).unwrap();
    let invalid = Request::Flash {
        ua: [12_000, 0],
        timeout_ms: 20,
        strobe: Strobe::Software,
    };
    assert_eq!(
        s.run(c.apply(&mut bus, &s, invalid)),
        Err(Invalid::Fallback(1).into())
    );
    let p = s
        .run(c.apply(&mut bus, &s, pulse(Strobe::Software, 20)))
        .unwrap();
    assert_eq!(p.enable, 0x8f);
    target(&mut bus).transmit(true);
    assert_eq!(target(&mut bus).output(), Output::Transmit);
    assert_eq!(target(&mut bus).codes(), [Some(17), Some(24)]);
    target(&mut bus).transmit(false);
    assert_eq!(target(&mut bus).output(), Output::Flash);
    target(&mut bus).inject(Failure::Scale(77));
    let report = s.run(c.wait_flash(&mut bus, &s, TIME)).unwrap();
    assert_eq!(report.flags, Flags::TIMEOUT | Flags::TX | Flags::IVFM);
    assert_eq!(report.last_flash, 77);
}

#[test]
fn faults_disarm_and_read_clear_history_survives_a_partial_transfer() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), Settings::default());
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.apply(&mut bus, &s, TORCH)).unwrap();
    target(&mut bus).inject(Failure::Latch(Flags::CURRENT));
    assert_eq!(target(&mut bus).output(), Output::Torch);
    assert_eq!(s.run(c.status(&mut bus, &s)).unwrap().flags, Flags::CURRENT);
    assert_eq!(target(&mut bus).output(), Output::Off);
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut bus, &s)).unwrap();
    s.run(c.apply(&mut bus, &s, pulse(Strobe::Software, 100)))
        .unwrap();
    target(&mut bus).inject(Failure::Latch(Flags::THERMAL | Flags::NTC_OPEN));
    target(&mut bus).inject(Failure::Read(wire::FLAGS[1]));
    assert_eq!(
        s.run(c.status(&mut bus, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert_eq!(c.take_flags(), Flags::CURRENT | Flags::THERMAL);
    assert_eq!(target(&mut bus).output(), Output::Off);
    assert_eq!(
        s.run(c.start(&mut bus, &s)),
        Err(Fault::Latched(Flags::NTC_OPEN.0).into())
    );
    assert_eq!(c.take_flags(), Flags::NTC_OPEN);
    s.run(c.start(&mut bus, &s)).unwrap();
}

#[test]
fn stalled_timeout_and_failed_writes_are_explicitly_disarmed() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), Settings::default());
    s.run(c.start(&mut bus, &s)).unwrap();
    target(&mut bus).inject(Failure::Stuck);
    s.run(c.apply(&mut bus, &s, pulse(Strobe::Software, 10)))
        .unwrap();
    let bound = Bound::new(ms(20), ms(2));
    assert!(matches!(
        s.run_within(ms(21), c.wait_flash(&mut bus, &s, bound)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Flash,
            ..
        }))
    ));
    assert_eq!(target(&mut bus).output(), Output::Off);
    target(&mut bus).inject(Failure::Discard(wire::TORCH[1]));
    assert_eq!(
        s.run(c.apply(&mut bus, &s, TORCH)),
        Err(Fault::Verify(wire::TORCH[1]).into())
    );
    assert_eq!(target(&mut bus).raw()[1], 0);
    s.run(c.start(&mut bus, &s)).unwrap();
    target(&mut bus).inject(Failure::Reject(wire::ENABLE));
    assert_eq!(
        s.run(c.apply(&mut bus, &s, TORCH)),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(target(&mut bus).output(), Output::Off);
}

struct PauseOnEnable<'a>(&'a mut SimI2c);
impl Adapter for PauseOnEnable<'_> {
    type Error = ErrorKind;
    fn functionality(&self) -> Func {
        self.0.functionality()
    }
}
impl I2c for PauseOnEnable<'_> {
    async fn transfer<H: Sleep + Diag + ?Sized>(
        &mut self,
        h: &H,
        msgs: &mut [Msg<'_>],
    ) -> Result<(), ErrorKind> {
        self.0.transfer(h, msgs).await?;
        if matches!(msgs[0].buf, Buf::Write([wire::ENABLE, _])) {
            hw::wait::delay(h, ms(1)).await;
        }
        Ok(())
    }
}

#[test]
fn interrupted_enable_can_be_forced_off_without_replay() {
    let (s, mut bus, mut c) = setup(ModelConfig::default(), Settings::default());
    s.run(c.start(&mut bus, &s)).unwrap();
    assert!(
        s.run_within(us(500), c.apply(&mut PauseOnEnable(&mut bus), &s, TORCH))
            .is_none()
    );
    assert_eq!(c.state(), State::Programming);
    assert_eq!(target(&mut bus).output(), Output::Torch);
    s.run(c.off(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).output(), Output::Off);
    assert_eq!(c.state(), State::Failed);
    s.run(c.start(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).output(), Output::Off);
}

#[derive(Default)]
struct Enable(bool);
impl Gpio for Enable {
    type Pin = ();
    type Error = ();
    fn get(&self, (): ()) -> Result<bool, ()> {
        Ok(self.0)
    }
    fn set(&mut self, (): (), high: bool) -> Result<(), ()> {
        self.0 = high;
        Ok(())
    }
}

#[test]
fn hw_enable_is_released_on_probe_error_or_host_removal() {
    let mut en = Enable::default();
    let line = Line {
        pin: (),
        active_low: false,
    };
    let (s, mut bus, mut c) = setup(
        ModelConfig {
            id: 7,
            ..ModelConfig::default()
        },
        Settings::default(),
    );
    assert_eq!(
        s.run(c.power_on(&mut bus, &s, &mut en, line, ms(1))),
        Err(Unsupported::Identity(7).into())
    );
    assert!(!en.0);
    assert_eq!(target(&mut bus).writes(), []);
    let (s, mut bus, mut c) = setup(
        ModelConfig {
            ready: us(200),
            ..ModelConfig::default()
        },
        Settings::default(),
    );
    s.run(c.power_on(&mut bus, &s, &mut en, line, ms(1)))
        .unwrap();
    assert!(en.0);
    s.run(c.apply(&mut bus, &s, TORCH)).unwrap();
    bus.vanish();
    assert_eq!(s.run(c.off(&mut bus, &s)), Err(Error::Gone));
    c.cut_power(&s, &mut en, line).unwrap();
    assert!(!en.0);
    assert_eq!(c.state(), State::Gone);
}
