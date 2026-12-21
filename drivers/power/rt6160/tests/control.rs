//! Power, GPIO, voltage and fault paths against a target that loses
//! its configuration whenever the enable line drops.
use gpio::{Gpio, Line};
use hw::{Instant, time::us};
use i2c::{Addr, ErrorKind};
use i2c_model::{PauseAfter, SimI2c, TargetBus};
use rt6160::{
    Bank, Config, Controller, Error, Fault, Faults, Invalid, Mode, Ramp, Settings, State,
    Unsupported, Voltage, wire,
};
use rt6160_model::{Fault as Failure, ModelConfig, RegulatorModel};
use sim::{DMA_BASE, FlatRegs, Sim};

const ADDR: Addr = Addr::new(0x37);
const EN: Line<usize> = Line {
    pin: 0,
    active_low: true,
};
type S = Sim<FlatRegs>;

#[derive(Default)]
struct Pins {
    levels: [bool; 2],
    fail: bool,
}
impl Gpio for Pins {
    type Pin = usize;
    type Error = ();
    fn set(&mut self, p: usize, on: bool) -> Result<(), ()> {
        if self.fail {
            return Err(());
        }
        self.levels[p] = on;
        Ok(())
    }
    fn get(&self, p: usize) -> Result<bool, ()> {
        Ok(self.levels[p])
    }
}

fn setup(cfg: ModelConfig) -> (S, SimI2c) {
    (
        Sim::new(FlatRegs::new(0), DMA_BASE),
        SimI2c::new(TargetBus::new().with(ADDR, RegulatorModel::new(cfg))),
    )
}
fn target(bus: &mut SimI2c) -> &mut RegulatorModel {
    bus.bus.target_mut(ADDR).unwrap()
}
fn settings() -> Settings {
    Settings {
        active: Voltage::exact(3_300_000).unwrap(),
        suspend: Voltage::exact(2_500_000).unwrap(),
        mode: Mode::ForcedPwm,
        ramp: Ramp::Mv2_5,
    }
}

#[test]
fn inherits_both_banks_then_updates_only_changed_fields() {
    for low in [false, true] {
        let (s, mut bus) = setup(ModelConfig {
            control: 0xc0,
            low: 0x80 | 0x19,
            high: 30,
            ..ModelConfig::default()
        });
        let mut ctrl = Controller::new(Config::new(ADDR, low)).unwrap();
        assert_eq!(s.run(ctrl.start(&mut bus, &s)).unwrap().id, wire::VENDOR_ID);
        assert_eq!(s.now(), Instant::ZERO + us(100));
        assert_eq!(ctrl.state(), State::Enabled);
        let expected = if low {
            Settings::decode(0, 25, 30)
        } else {
            Settings::decode(0, 30, 25)
        };
        assert_eq!(ctrl.settings(), Some(expected));
        assert_eq!(target(&mut bus).writes(), []);
        let next = settings();
        s.run(ctrl.apply(&mut bus, &s, next)).unwrap();
        let model = target(&mut bus);
        let (active, suspend) = if low { (4, 5) } else { (5, 4) };
        let active_bits = if low { 0x80 } else { 0 };
        let suspend_bits = if low { 0 } else { 0x80 };
        assert_eq!(
            model.writes(),
            &[
                (1, 0xc9),
                (suspend, suspend_bits | 0x13),
                (active, active_bits | 0x33)
            ]
        );
        let before = s.now();
        s.run(ctrl.apply(&mut bus, &s, next)).unwrap();
        assert_eq!(target(&mut bus).writes().len(), 3);
        assert_eq!(s.now(), before);
        s.run(ctrl.set_voltage(
            &mut bus,
            &s,
            Bank::Suspend,
            Voltage::exact(2_625_000).unwrap(),
        ))
        .unwrap();
        assert_eq!(
            target(&mut bus).writes().last(),
            Some(&(suspend, suspend_bits | 0x18))
        );
        assert_eq!(s.now(), before + us(50));
    }
}

#[test]
fn gpio_enable_cache_restore_and_alternate_selector() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, true)).unwrap();
    let mut gpio = Pins::default();
    ctrl.configure(settings()).unwrap();
    s.run(ctrl.enable(&mut bus, &s, &mut gpio, EN)).unwrap();
    assert!(!gpio.levels[0]);
    let before = s.now();
    s.run(ctrl.select(&mut gpio, &s, 1, Bank::Suspend)).unwrap();
    assert!(gpio.levels[1]);
    assert_eq!(s.now(), before + us(320));
    s.run(ctrl.select(&mut gpio, &s, 1, Bank::Active)).unwrap();
    assert!(!gpio.levels[1]);
    assert_eq!(ctrl.configure(settings()), Err(Invalid::State.into()));
    ctrl.disable(&mut gpio, &s, EN).unwrap();
    assert!(gpio.levels[0]);
    assert_eq!(ctrl.state(), State::Stopped);
    target(&mut bus).power(false, s.now());
    assert_eq!(target(&mut bus).raw()[4], 0);
    assert_eq!(s.run(ctrl.status(&mut bus, &s)), Err(Invalid::State.into()));
    target(&mut bus).power(true, s.now());
    s.run(ctrl.enable(&mut bus, &s, &mut gpio, EN)).unwrap();
    let model = target(&mut bus);
    assert_eq!(model.writes().len(), 6);
    assert_eq!(model.raw()[4], settings().active.code());
    assert_eq!(model.raw()[5], settings().suspend.code());
}

#[test]
fn first_probe_checks_address_time_and_optional_identity() {
    let (s, mut bus) = setup(ModelConfig {
        id: 0x92,
        ..ModelConfig::default()
    });
    for addr in [Addr::new(0), Addr::ten(0x33).unwrap(), Addr::new(127)] {
        assert!(Controller::new(Config::new(addr, true)).is_err());
    }
    let mut cfg = Config::new(ADDR, false);
    cfg.timeouts.ready = us(50);
    cfg.expected_id = Some(0xa8);
    cfg.initial = Some(settings());
    let mut ctrl = Controller::new(cfg).unwrap();
    assert_eq!(
        s.run(ctrl.start(&mut bus, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert_eq!(
        s.run(ctrl.start(&mut bus, &s)),
        Err(Unsupported::Identity(0x92).into())
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(target(&mut bus).writes(), []);
}

#[test]
fn failed_multi_register_update_restores_last_committed_values() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let image = ctrl.settings();
    target(&mut bus).inject(Failure::Discard(wire::VSELH));
    assert_eq!(
        s.run(ctrl.apply(&mut bus, &s, settings())),
        Err(Fault::Verify(wire::VSELH).into())
    );
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(ctrl.settings(), image);
    assert_eq!(target(&mut bus).raw()[4], 19);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).raw()[4], 0);
    assert_eq!(target(&mut bus).raw()[1], 0);
    target(&mut bus).inject(Failure::Reject(wire::CNTL));
    assert_eq!(
        s.run(ctrl.apply(&mut bus, &s, settings())),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn cancellation_requires_restart_before_access() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert!(
        s.run_within(us(1), ctrl.apply(&mut bus, &s, settings()))
            .is_none()
    );
    assert_eq!(ctrl.state(), State::Configuring);
    assert_eq!(s.run(ctrl.status(&mut bus, &s)), Err(Invalid::State.into()));
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).raw()[5], 0);
    assert_eq!(ctrl.settings(), Some(Settings::decode(0, 0, 0)));
}

#[test]
fn fault_flags_are_live_and_gpio_errors_block_programming() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, true)).unwrap();
    let mut gpio = Pins {
        fail: true,
        ..Pins::default()
    };
    assert_eq!(
        s.run(ctrl.enable(&mut bus, &s, &mut gpio, EN)),
        Err(Fault::Gpio.into())
    );
    assert_eq!(bus.transfers, 0);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    target(&mut bus).inject(Failure::Status(0x1f));
    let f = s.run(ctrl.status(&mut bus, &s)).unwrap().faults;
    assert_eq!(
        f,
        Faults::OVER_TEMP | Faults::UNDER_VOLTAGE | Faults::OVER_CURRENT | Faults::FAIL
    );
    target(&mut bus).inject(Failure::Status(0));
    assert!(s.run(ctrl.status(&mut bus, &s)).unwrap().faults.is_empty());
    assert_eq!(ctrl.disable(&mut gpio, &s, EN), Err(Fault::Gpio.into()));
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn removed_adapter_does_not_prevent_releasing_enable() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    target(&mut bus).vanish();
    assert_eq!(
        s.run(ctrl.status(&mut bus, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    bus.vanish();
    assert_eq!(s.run(ctrl.start(&mut bus, &s)), Err(Error::Gone));
    let mut gpio = Pins::default();
    ctrl.disable(&mut gpio, &s, EN).unwrap();
    assert_eq!(ctrl.state(), State::Gone);
    assert!(gpio.levels[0]);
}

const HIGH: Voltage = Voltage::decode(100);

#[test]
fn stop_with_en_high_preserves_forward_and_rollback_intervals() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let old = ctrl.settings();
    let before = s.now();
    assert!(
        s.run_within(us(25), ctrl.set_voltage(&mut bus, &s, Bank::Active, HIGH))
            .is_none()
    );
    ctrl.stop(&s);
    assert!(s.run_within(us(1200), ctrl.start(&mut bus, &s)).is_none());
    assert_eq!(target(&mut bus).raw()[5], 100);
    assert_eq!(ctrl.settings(), old);
    assert!(s.run_within(us(1600), ctrl.start(&mut bus, &s)).is_none());
    assert_eq!(target(&mut bus).raw()[5], 0);
    ctrl.stop(&s);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    // 100 steps of 25 mV at 1 mV/µs in each direction.
    assert_eq!(s.now().since(before), us(5000));
    assert_eq!(ctrl.settings(), old);
    assert_eq!(target(&mut bus).writes(), [(5, 100), (5, 0)]);
}

#[test]
fn bank_switch_retains_a_live_deadline_or_unknown_gpio_result() {
    for fail in [false, true] {
        let (s, mut bus) = setup(ModelConfig {
            high: HIGH.code(),
            ..ModelConfig::default()
        });
        let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
        let mut gpio = Pins {
            fail,
            ..Pins::default()
        };
        s.run(ctrl.start(&mut bus, &s)).unwrap();
        let before = s.now();
        let selected = s.run_within(us(150), ctrl.select(&mut gpio, &s, 1, Bank::Active));
        if fail {
            assert_eq!(selected, Some(Err(Fault::Gpio.into())));
        } else {
            assert!(selected.is_none());
            assert!(gpio.levels[1]);
        }
        ctrl.stop(&s);
        assert!(s.run_within(us(1000), ctrl.start(&mut bus, &s)).is_none());
        assert_eq!(ctrl.state(), State::Configuring);
        s.run(ctrl.start(&mut bus, &s)).unwrap();
        assert_eq!(s.now().since(before), us(2500));
        assert_eq!(target(&mut bus).writes(), []);
    }
}

#[test]
fn lost_selector_completion_waits_from_transport_recovery() {
    // The first three reads precede the selector write and readback.
    for ack in 4..=5 {
        let (s, mut bus) = setup(ModelConfig::default());
        let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
        s.run(ctrl.start(&mut bus, &s)).unwrap();
        let mut paused = PauseAfter::new(bus, ack);
        assert!(
            s.run_within(
                us(2800),
                ctrl.set_voltage(&mut paused, &s, Bank::Active, HIGH)
            )
            .is_none()
        );
        let mut bus = paused.into_inner();
        ctrl.stop(&s);
        assert!(s.run_within(us(1100), ctrl.start(&mut bus, &s)).is_none());
        assert_eq!(target(&mut bus).raw()[5], HIGH.code());
        // Restart also reads the device ID. Lose its compensation reply.
        let mut paused = PauseAfter::new(bus, ack + 1);
        assert!(
            s.run_within(us(3000), ctrl.start(&mut paused, &s))
                .is_none()
        );
        let mut bus = paused.into_inner();
        assert_eq!(target(&mut bus).raw()[5], 0);
        let before = s.now();
        ctrl.stop(&s);
        s.run(ctrl.start(&mut bus, &s)).unwrap();
        assert_eq!(s.now().since(before), us(2500));
        assert_eq!(ctrl.state(), State::Enabled);
        assert_eq!(target(&mut bus).writes(), [(5, 100), (5, 0)]);
    }
}

#[test]
fn discard_after_first_bank_and_failed_restore_keep_the_last_image() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut ctrl = Controller::new(Config::new(ADDR, true)).unwrap();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let old = ctrl.settings();
    target(&mut bus).inject(Failure::Discard(wire::VSELL));
    let next = Settings::decode(1, 30, 100);
    assert_eq!(
        s.run(ctrl.apply(&mut bus, &s, next)),
        Err(Fault::Verify(wire::VSELL).into())
    );
    assert_eq!(target(&mut bus).raw()[5], 100);
    ctrl.stop(&s);
    target(&mut bus).inject(Failure::Discard(wire::VSELH));
    let before = s.now();
    assert_eq!(
        s.run(ctrl.start(&mut bus, &s)),
        Err(Fault::Verify(wire::VSELH).into())
    );
    assert!(s.now().since(before) >= us(1000));
    assert_eq!(ctrl.settings(), old);
    assert_eq!(ctrl.state(), State::Failed);
    ctrl.stop(&s);
    let before = s.now();
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert!(s.now().since(before) >= us(5000));
    assert_eq!(target(&mut bus).raw()[5], 0);
    assert_eq!(ctrl.settings(), old);
}

#[test]
fn can_drop_enable_during_recovery_then_restore_after_a_real_reset() {
    let (s, mut bus) = setup(ModelConfig::default());
    let mut gpio = Pins::default();
    let mut ctrl = Controller::new(Config::new(ADDR, false)).unwrap();
    s.run(ctrl.enable(&mut bus, &s, &mut gpio, EN)).unwrap();
    assert!(
        s.run_within(us(10), ctrl.set_voltage(&mut bus, &s, Bank::Active, HIGH))
            .is_none()
    );
    let before = s.now();
    ctrl.disable(&mut gpio, &s, EN).unwrap();
    assert_eq!(s.now(), before);
    assert!(gpio.levels[0]);
    target(&mut bus).power(false, s.now());
    ctrl.configure(settings()).unwrap();
    target(&mut bus).power(true, s.now());
    s.run(ctrl.enable(&mut bus, &s, &mut gpio, EN)).unwrap();
    assert_eq!(ctrl.state(), State::Enabled);
    assert_eq!(target(&mut bus).raw()[5], settings().active.code());
    assert_eq!(target(&mut bus).raw()[4], settings().suspend.code());
}
