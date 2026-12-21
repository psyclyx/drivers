//! End-to-end software test access, regulators, sequencing, GPIO and
//! IRQ worker behavior on a target that implements the wire protocol.
use gpio::{Gpio, Line};
use hw::{
    Bound, Instant,
    time::{ms, us},
};
use i2c::{Addr, ErrorKind};
use i2c_model::{PauseAfter, SimI2c, TargetBus};
use sim::{DMA_BASE, FlatRegs, Sim};
use slg51002::{
    Config, Controller, Direction, Error, Fault, FaultLog, Faults, Invalid, IrqMask, Mode, Patch,
    PinState, PowerLines,
    Rail::{self, Ldo1, Ldo2, Ldo5, Ldo6, Ldo7, Ldo8},
    Revision, Slot, State, Status, Unsupported, Wait, regs,
};
use slg51002_model::{Fault as Failure, ModelConfig, PmicModel};

const ADDR: Addr = Addr::new(0x55);
type S = Sim<FlatRegs>;
const READY: Bound = Bound::new(ms(2), us(100));

fn setup(cfg: ModelConfig) -> (S, SimI2c, Controller) {
    let bus = SimI2c::new(TargetBus::new().with(ADDR, PmicModel::new(cfg)));
    let ctrl = Controller::new(Config::new(ADDR, cfg.mode)).unwrap();
    (Sim::new(FlatRegs::new(0), DMA_BASE), bus, ctrl)
}
fn target(bus: &mut SimI2c) -> &mut PmicModel {
    bus.bus.target_mut(ADDR).unwrap()
}

#[test]
fn revision_aa_applies_all_channel_tuning_and_last_override_wins() {
    let cfg = ModelConfig {
        revision: Revision::Aa,
        bypass: Ldo6.bit() | Ldo5.bit(),
        ..ModelConfig::default()
    };
    let (s, mut bus, mut ctrl) = setup(cfg);
    let init = [Patch::masked(Ldo8.regs().conf2, 0x7f, 0x25).unwrap()];
    s.run(ctrl.start_with(&mut bus, &s, &init)).unwrap();
    let detected = ctrl.detected().unwrap();
    assert_eq!(detected.revision, Revision::Aa);
    assert!(detected.history.contains(FaultLog::POWER_ON));
    assert_eq!(detected.bypass, Ldo5.bit());
    let model = target(&mut bus);
    assert!(!model.protected());
    assert_eq!(
        &model.writes()[..4],
        &[
            (0x111a, 0x45),
            (0x111b, 0x53),
            (0x111c, 0x54),
            (0x111d, 0x4d)
        ]
    );
    for rail in Rail::ALL {
        let r = rail.regs();
        assert_eq!(model.raw(r.conf1), 0x0a);
        let expected = match rail {
            Ldo8 => 0x25,
            Ldo6 | Ldo7 => 0x2a,
            _ => 0x2d,
        };
        assert_eq!(model.raw(r.conf2), expected);
    }
    assert_eq!(model.raw(regs::SYSCTL_FAULT_LOG1), 0);
    assert_eq!(model.writes().last(), Some(&(regs::SYSCTL_TEST_EN, 0)));
    assert_eq!(model.raw(0x2963), 0);
}

#[test]
fn ab_inherits_limits_and_restricts_voltage_before_bus_access() {
    let mut cfg = ModelConfig::default();
    cfg.limits[0] = [10, 50];
    cfg.limits[7] = [100, 150];
    let (s, mut bus, mut ctrl) = setup(cfg);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert_eq!(target(&mut bus).writes(), []);
    let limits = ctrl.detected().unwrap().range(Ldo1).unwrap();
    assert_eq!(limits.list(9), None);
    assert_eq!(limits.list(10), Some(1_300_000));
    let before = bus.transfers;
    for (lo, hi) in [
        (1_200_000, 1_299_999),
        (1_700_001, 1_800_000),
        (1_450_001, 1_459_999),
    ] {
        assert!(matches!(
            s.run(ctrl.set_voltage(&mut bus, &s, Ldo1, lo, hi)),
            Err(Error::Invalid(Invalid::Voltage { .. }))
        ));
    }
    assert_eq!(bus.transfers, before);
    let selected = s
        .run(ctrl.set_voltage(&mut bus, &s, Ldo8, 905_001, 920_000))
        .unwrap();
    assert_eq!((selected.selector, selected.uv), (102, 910_000));
    assert_eq!(
        s.run(ctrl.voltage(&mut bus, &s, Ldo8, false)).unwrap(),
        selected
    );
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo1, true)).unwrap();
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo8, true)).unwrap();
    assert_eq!(s.run(ctrl.enabled(&mut bus, &s)).unwrap(), 0x81);
    assert_eq!(
        s.run(ctrl.wait_ready(&mut bus, &s, Ldo8, READY)).unwrap(),
        Status::On
    );
    assert_eq!(s.now(), Instant::ZERO + us(10_300));
    assert_eq!(
        s.run(ctrl.voltage(&mut bus, &s, Ldo8, true)).unwrap(),
        selected
    );
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo8, false)).unwrap();
    assert_eq!(s.run(ctrl.status(&mut bus, &s, Ldo8)).unwrap(), Status::Off);
    assert_eq!(s.run(ctrl.enabled(&mut bus, &s)).unwrap(), 1);
}

#[test]
fn identity_fuse_and_address_mismatches_are_reported() {
    let mut cfg = ModelConfig::default();
    cfg.limits[6] = [32, 30];
    let (s, mut bus, mut ctrl) = setup(cfg);
    assert!(Controller::new(Config::new(Addr::new(0), Mode::Ldo)).is_err());
    assert!(Controller::new(Config::new(Addr::ten(0x70).unwrap(), Mode::Ldo)).is_err());
    let mut other = Config::new(ADDR, Mode::Ldo);
    other.expected_id = Some(Revision::Aa.id());
    let mut rejected = Controller::new(other).unwrap();
    assert_eq!(
        s.run(rejected.start(&mut bus, &s)),
        Err(Unsupported::Identity(Revision::Ab.id()).into())
    );
    assert_eq!(target(&mut bus).writes(), []);
    assert_eq!(
        s.run(ctrl.start(&mut bus, &s)),
        Err(Fault::Limits(7).into())
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn bypass_is_detected_and_control_mode_forbids_voltage_changes() {
    let cfg = ModelConfig {
        bypass: Ldo5.bit(),
        mode: Mode::Control,
        ..ModelConfig::default()
    };
    let (s, mut bus, mut ctrl) = setup(cfg);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert_eq!(
        s.run(ctrl.set_voltage(&mut bus, &s, Ldo5, 1_700_000, 1_700_000)),
        Err(Unsupported::Bypass(5).into())
    );
    assert_eq!(
        s.run(ctrl.set_voltage(&mut bus, &s, Ldo2, 1_700_000, 1_700_000)),
        Err(Unsupported::Mode.into())
    );
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo5, true)).unwrap();
    assert_eq!(
        s.run(ctrl.wait_ready(&mut bus, &s, Ldo5, READY)),
        Ok(Status::Bypass)
    );
    s.run(ctrl.set_pin(&mut bus, &s, 2, true)).unwrap();
    assert_eq!(target(&mut bus).raw(0x1712), 1);
    assert!(!target(&mut bus).protected());
}

#[test]
fn startup_and_runtime_current_faults_and_missing_regulation() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    target(&mut bus).inject(Failure::NoRegulation(Ldo7, true));
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo7, true)).unwrap();
    assert!(matches!(
        s.run_within(ms(3), ctrl.wait_ready(&mut bus, &s, Ldo7, READY)),
        Some(Err(Error::Timeout {
            waiting_for: Wait::Voltage(7),
            ..
        }))
    ));
    target(&mut bus).inject(Failure::OverCurrent(Ldo7, true));
    assert_eq!(
        s.run(ctrl.wait_ready(&mut bus, &s, Ldo7, READY)),
        Err(Fault::Current(7).into())
    );
    assert_eq!(s.run(ctrl.status(&mut bus, &s, Ldo7)), Ok(Status::Error));
    target(&mut bus).inject(Failure::OverCurrent(Ldo7, false));
    target(&mut bus).inject(Failure::NoRegulation(Ldo7, false));
    assert_eq!(
        s.run(ctrl.wait_ready(&mut bus, &s, Ldo7, READY)),
        Ok(Status::On)
    );
}

#[test]
fn pin_input_output_and_gpio_guard_for_suspend() {
    let cfg = ModelConfig {
        revision: Revision::Other(0x0102),
        ..ModelConfig::default()
    };
    let (s, mut bus, mut ctrl) = setup(cfg);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    target(&mut bus).inputs(0x04);
    let input = PinState {
        direction: Direction::Input,
        high: true,
    };
    assert_eq!(s.run(ctrl.pin(&mut bus, &s, 2)), Ok(input));
    let output = PinState {
        direction: Direction::Output,
        high: true,
    };
    s.run(ctrl.configure_pin(&mut bus, &s, 2, output)).unwrap();
    assert_eq!(s.run(ctrl.pin(&mut bus, &s, 2)), Ok(output));
    assert!(!target(&mut bus).protected());
    assert_eq!(s.run(ctrl.can_suspend(&mut bus, &s)), Ok(false));
    assert_eq!(s.run(ctrl.stop(&mut bus, &s)), Err(Invalid::Busy.into()));
    assert_eq!(ctrl.state(), State::Ready);
    s.run(ctrl.set_pin(&mut bus, &s, 2, false)).unwrap();
    s.run(ctrl.configure_pin(&mut bus, &s, 2, input)).unwrap();
    assert_eq!(s.run(ctrl.pin(&mut bus, &s, 2)), Ok(input));
    assert_eq!(
        s.run(ctrl.pin(&mut bus, &s, 4)),
        Err(Invalid::Pin(4).into())
    );
    assert_eq!(s.run(ctrl.can_suspend(&mut bus, &s)), Ok(true));
    assert!(!target(&mut bus).protected());
}

#[test]
fn sequence_modes_have_distinct_matrix_orders_and_shared_timing_nibbles() {
    let slot = Slot {
        up: 2,
        down: 3,
        min_up: 0x32,
        min_down: 0x21,
        max_up: 3,
        max_down: 0,
    };
    let other = Slot {
        max_up: 2,
        max_down: 3,
        ..slot
    };
    let mut init = slot.patches(2).unwrap().to_vec();
    init.extend(other.patches(3).unwrap());
    for (mode, mask) in [(Mode::SequenceGpio, 0x12), (Mode::Sequence, 0x21)] {
        let (s, mut bus, mut ctrl) = setup(ModelConfig {
            mode,
            ..ModelConfig::default()
        });
        s.run(ctrl.start_with(&mut bus, &s, &init)).unwrap();
        assert_eq!(target(&mut bus).raw(0x1913), 0xe3);
        assert_eq!(target(&mut bus).raw(0x1902), 0x32);
        assert_eq!(target(&mut bus).raw(0x190a), 0x32);
        assert_eq!(target(&mut bus).raw(0x190b), 0x21);
        assert_eq!(
            s.run(ctrl.set_enabled(&mut bus, &s, Ldo1, true)),
            Err(Unsupported::Mode.into())
        );
        let output = PinState {
            direction: Direction::Output,
            high: true,
        };
        s.run(ctrl.configure_pin(&mut bus, &s, 0, output)).unwrap();
        s.run(ctrl.set_pin(&mut bus, &s, 5, true)).unwrap();
        assert_eq!(target(&mut bus).raw(regs::SYSCTL_MATRIX_CONF_A), mask);
        assert_eq!(s.run(ctrl.pin(&mut bus, &s, 0)), Ok(output));
        assert_eq!(s.run(ctrl.pin(&mut bus, &s, 5)), Ok(output));
        let input = PinState {
            direction: Direction::Input,
            high: false,
        };
        assert_eq!(
            s.run(ctrl.configure_pin(&mut bus, &s, 5, input)),
            Err(Unsupported::Input(5).into())
        );
        assert_eq!(s.run(ctrl.stop(&mut bus, &s)), Err(Invalid::Busy.into()));
    }
    assert!(slot.patches(6).is_err());
    for addr in [
        regs::SYSCTL_TEST_EN,
        regs::OTP_EVENT,
        0x78fe,
        0x78ff,
        0x8000,
        0x1109,
        Ldo8.regs().vsel,
    ] {
        assert_eq!(Patch::masked(addr, 1, 1), Err(Invalid::Patch(addr)));
    }
}

#[test]
fn events_cover_channel_eight_keep_live_state_and_respect_masks() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    for rail in [Ldo1, Ldo2, Ldo8] {
        s.run(ctrl.set_enabled(&mut bus, &s, rail, true)).unwrap();
    }
    s.advance(ms(1));
    let mask = IrqMask {
        current: Ldo1.bit(),
        system: regs::MATRIX_EVENT,
        otp: true,
    };
    s.run(ctrl.set_irq_mask(&mut bus, &s, mask)).unwrap();
    for f in [
        Failure::OverCurrent(Ldo1, true),
        Failure::Matrix,
        Failure::Otp,
    ] {
        target(&mut bus).inject(f);
    }
    assert!(!bus.bus.any_irq());
    target(&mut bus).inject(Failure::OverCurrent(Ldo8, true));
    target(&mut bus).inject(Failure::Temperature(true));
    assert!(bus.bus.any_irq());
    let events = s.run(ctrl.take_irq(&mut bus, &s)).unwrap();
    assert_eq!(events.over_current, 0x80);
    assert_eq!(events.limit_live, 0x81);
    assert_eq!(events.faults(Ldo1), Faults::NONE);
    assert_eq!(events.faults(Ldo2), Faults::OVER_TEMP);
    assert_eq!(events.faults(Ldo8), Faults::OVER_CURRENT);
    assert_eq!(events.system, regs::HIGH_TEMP);
    assert!(!events.otp_crc);
    assert!(!bus.bus.any_irq());
    let events = s.run(ctrl.take_irq(&mut bus, &s)).unwrap();
    assert_eq!(events.over_current, 0);
    assert_eq!(events.limit_live, 0x81);
    assert_eq!(events.system, 0);
    assert_eq!(events.live, regs::HIGH_TEMP);
}

#[test]
fn irq_worker_retains_complete_banks_after_late_fault() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let m = target(&mut bus);
    m.inject(Failure::OverCurrent(Ldo1, true));
    m.inject(Failure::OverCurrent(Ldo8, true));
    m.inject(Failure::Otp);
    m.inject(Failure::Read(Ldo8.regs().event));
    assert_eq!(
        s.run(ctrl.take_irq(&mut bus, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    assert_eq!(ctrl.pending().over_current, 1);
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let events = s.run(ctrl.take_irq(&mut bus, &s)).unwrap();
    assert_eq!(events.over_current, 0x81);
    assert!(events.otp_crc);
    assert_eq!(ctrl.pending().over_current, 0);
    assert!(!bus.bus.any_irq());
}

#[test]
fn failed_protected_operation_always_attempts_to_exit() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    let patch = Patch::masked(0x1600, 0xff, 0x55).unwrap();
    for (fail, error) in [
        (Failure::Open, Fault::TestMode),
        (Failure::Reject(0x1600), Fault::Bus(ErrorKind::DataNak)),
        (Failure::Discard(0x1600), Fault::Verify(0x1600)),
    ] {
        target(&mut bus).inject(fail);
        assert_eq!(
            s.run(ctrl.start_with(&mut bus, &s, &[patch])),
            Err(error.into())
        );
        assert_eq!(ctrl.state(), State::Failed);
        assert!(!target(&mut bus).protected());
    }
    target(&mut bus).inject(Failure::Close);
    assert_eq!(
        s.run(ctrl.start_with(&mut bus, &s, &[patch])),
        Err(Fault::Bus(ErrorKind::DataNak).into())
    );
    assert!(target(&mut bus).protected());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert!(!target(&mut bus).protected());
}

#[test]
fn cancelling_after_unlock_requires_restart_and_closes_the_bank() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    let output = PinState {
        direction: Direction::Output,
        high: true,
    };
    assert!(
        s.run_within(
            us(500),
            ctrl.configure_pin(&mut PauseAfter::every(&mut bus, ms(1)), &s, 1, output)
        )
        .is_none()
    );
    assert!(target(&mut bus).protected());
    assert_eq!(ctrl.state(), State::Programming);
    assert_eq!(s.run(ctrl.pin(&mut bus, &s, 1)), Err(Invalid::State.into()));
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    assert!(!target(&mut bus).protected());
}

#[derive(Default)]
struct Supply {
    log: Vec<(u8, bool)>,
    fail: Option<u8>,
    ignore: Option<u8>,
}
impl Gpio for Supply {
    type Pin = u8;
    type Error = ();
    fn get(&self, pin: u8) -> Result<bool, ()> {
        self.log
            .iter()
            .rev()
            .find(|(p, _)| *p == pin)
            .map(|(_, v)| *v)
            .ok_or(())
    }
    fn set(&mut self, pin: u8, high: bool) -> Result<(), ()> {
        if self.fail == Some(pin) {
            return Err(());
        }
        if self.ignore != Some(pin) {
            self.log.push((pin, high));
        }
        Ok(())
    }
}

#[test]
fn external_power_order_idle_and_active_output_interlock() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut g = Supply::default();
    let pin = |index| Line {
        pin: index,
        active_low: index == 1,
    };
    let lines = PowerLines {
        buck_boost: Some(pin(0)),
        buck: Some(pin(1)),
        select: pin(2),
        power_up: Some(pin(3)),
    };
    assert_eq!(ctrl.idle_deadline(), None);
    s.run(ctrl.power_on(&mut bus, &s, &mut g, lines, &[]))
        .unwrap();
    assert_eq!(g.log, [(0, true), (1, false), (2, true), (3, true)]);
    assert_eq!(s.now(), Instant::ZERO + ms(15));
    assert_eq!(ctrl.idle_deadline(), Some(s.now() + ms(500)));
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo6, true)).unwrap();
    assert_eq!(
        s.run(ctrl.power_off(&mut bus, &s, &mut g, lines)),
        Err(Invalid::Busy.into())
    );
    assert_eq!(g.log.len(), 4);
    s.run(ctrl.set_enabled(&mut bus, &s, Ldo6, false)).unwrap();
    s.run(ctrl.power_off(&mut bus, &s, &mut g, lines)).unwrap();
    assert_eq!(s.now(), Instant::ZERO + ms(28));
    assert_eq!(
        &g.log[4..],
        &[(3, false), (2, false), (1, true), (0, false)]
    );
    assert_eq!(ctrl.state(), State::Stopped);
    g.fail = Some(1);
    assert_eq!(
        s.run(ctrl.power_on(&mut bus, &s, &mut g, lines, &[])),
        Err(Fault::Gpio.into())
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn target_loss_and_host_removal() {
    let (s, mut bus, mut ctrl) = setup(ModelConfig::default());
    s.run(ctrl.start(&mut bus, &s)).unwrap();
    target(&mut bus).vanish();
    assert_eq!(
        s.run(ctrl.enabled(&mut bus, &s)),
        Err(Fault::Bus(ErrorKind::NoAck).into())
    );
    bus.vanish();
    assert_eq!(s.run(ctrl.start(&mut bus, &s)), Err(Error::Gone));
    assert_eq!(ctrl.state(), State::Gone);
    assert_eq!(s.run(ctrl.stop(&mut bus, &s)), Err(Error::Gone));
}

#[test]
fn physical_owners_vote_over_fuse_ranges_and_wait_for_regulation() {
    use regulator::demand::{Consumer, Demand, Manager};
    let (s, mut transport, mut c) = setup(ModelConfig::default());
    let mut votes = Manager::new([Ldo1, Ldo1]);
    let [mut client, mut peer] = votes.consumers([0, 1]).unwrap();
    assert!(c.outputs(READY).is_err());
    s.run(c.start(&mut transport, &s)).unwrap();
    assert!(c.outputs(Bound::new(ms(1), us(0))).is_err());
    let first = Demand {
        voltage: Some((1_700_001, 1_800_000)),
        ..Demand::ON
    };
    let second = Demand {
        voltage: Some((1_729_000, 1_825_000)),
        ..Demand::ON
    };
    {
        let mut outputs = c.outputs(READY).unwrap();
        s.run(client.demand(&mut votes.bind(&mut outputs, &mut transport), &s, first))
            .unwrap();
    }
    assert_eq!(s.run(c.status(&mut transport, &s, Ldo1)), Ok(Status::On));
    assert_eq!(
        s.run(c.voltage(&mut transport, &s, Ldo1, true)).unwrap().uv,
        1_710_000
    );
    let before = transport.transfers;
    {
        let mut outputs = c.outputs(READY).unwrap();
        let bad = Demand {
            load_ua: Some(1),
            ..first
        };
        assert_eq!(
            s.run(peer.demand(&mut votes.bind(&mut outputs, &mut transport), &s, bad)),
            Err(hw::Kind::Unsupported)
        );
        assert_eq!(votes.pending(), None);
        let hole = Demand {
            voltage: Some((1_720_001, 1_729_999)),
            ..first
        };
        assert_eq!(
            s.run(peer.demand(&mut votes.bind(&mut outputs, &mut transport), &s, hole)),
            Err(hw::Kind::Invalid)
        );
        assert_eq!(transport.transfers, before);
        s.run(peer.demand(&mut votes.bind(&mut outputs, &mut transport), &s, second))
            .unwrap();
    }
    assert_eq!(
        s.run(c.voltage(&mut transport, &s, Ldo1, true)).unwrap().uv,
        1_730_000
    );
    {
        let mut outputs = c.outputs(READY).unwrap();
        s.run(peer.demand(
            &mut votes.bind(&mut outputs, &mut transport),
            &s,
            Demand::OFF,
        ))
        .unwrap();
    }
    assert_eq!(
        s.run(c.voltage(&mut transport, &s, Ldo1, true)).unwrap().uv,
        1_710_000
    );
    s.run(client.demand(
        &mut votes.bind(&mut c.outputs(READY).unwrap(), &mut transport),
        &s,
        Demand::OFF,
    ))
    .unwrap();
    assert_eq!(s.run(c.status(&mut transport, &s, Ldo1)), Ok(Status::Off));
    s.run(c.stop(&mut transport, &s)).unwrap();
}

#[test]
fn shared_supply_recovers_lost_voltage_ack_and_ready_timeout() {
    use regulator::demand::{Consumer, Demand, Manager};
    let (s, mut transport, mut c) = setup(ModelConfig::default());
    let mut votes = Manager::new([Ldo7]);
    let [mut client] = votes.consumers([0]).unwrap();
    s.run(c.start(&mut transport, &s)).unwrap();
    target(&mut transport).inject(Failure::NoRegulation(Ldo7, true));
    {
        let mut outputs = c.outputs(READY).unwrap();
        assert!(
            s.run(client.demand(
                &mut votes.bind(&mut outputs, &mut transport),
                &s,
                Demand::ON
            ))
            .is_err()
        );
    }
    assert_eq!(votes.pending(), Some(Ldo7));
    assert!(s.run(c.enabled(&mut transport, &s)).unwrap() & Ldo7.bit() != 0);
    target(&mut transport).inject(Failure::NoRegulation(Ldo7, false));
    s.run(
        votes
            .bind(&mut c.outputs(READY).unwrap(), &mut transport)
            .recover(&s),
    )
    .unwrap();
    assert_eq!(s.run(c.enabled(&mut transport, &s)).unwrap(), 0);
    let first = Demand {
        voltage: Some((900_000, 910_000)),
        ..Demand::ON
    };
    let second = Demand {
        voltage: Some((960_000, 970_000)),
        ..Demand::ON
    };
    s.run(client.demand(
        &mut votes.bind(&mut c.outputs(READY).unwrap(), &mut transport),
        &s,
        first,
    ))
    .unwrap();
    let old = s.run(c.voltage(&mut transport, &s, Ldo7, true)).unwrap();
    {
        let mut outputs = c.outputs(READY).unwrap();
        let mut slow = PauseAfter::every(&mut transport, ms(1));
        assert_eq!(
            s.run_within(
                us(1500),
                client.demand(&mut votes.bind(&mut outputs, &mut slow), &s, second)
            ),
            None
        );
    }
    assert_eq!(c.state(), State::Programming);
    assert_eq!(votes.pending(), Some(Ldo7));
    s.run(c.start(&mut transport, &s)).unwrap();
    s.run(
        votes
            .bind(&mut c.outputs(READY).unwrap(), &mut transport)
            .recover(&s),
    )
    .unwrap();
    assert_eq!(
        s.run(c.voltage(&mut transport, &s, Ldo7, true)).unwrap(),
        old
    );
    s.run(client.demand(
        &mut votes.bind(&mut c.outputs(READY).unwrap(), &mut transport),
        &s,
        Demand::OFF,
    ))
    .unwrap();
    s.run(c.stop(&mut transport, &s)).unwrap();
}

#[test]
fn shared_supply_future_is_send_with_a_cci_adapter() {
    use qcom_cci::{Config as HostConfig, Controller as Host, Master, Speed, Timing};
    use regulator::demand::{Consumer, Demand, Manager};
    let (s, mut transport, mut c) = setup(ModelConfig::default());
    s.run(c.start(&mut transport, &s)).unwrap();
    let mut votes = Manager::new([Ldo1]);
    let [mut client] = votes.consumers([0]).unwrap();
    let hz = 37_500_000;
    let mut host = Host::new(
        hw::testing::ZeroMmio,
        HostConfig::new(hz, [Timing::linux(hz, Speed::Fast), None]),
    )
    .unwrap();
    let mut adapter = host.port(Master::M0);
    let mut outputs = c.outputs(READY).unwrap();
    let mut bank = votes.bind(&mut outputs, &mut adapter);
    let f = client.demand(&mut bank, &hw::NopHal, Demand::ON);
    hw::testing::assert_send(&f);
    println!("physical {}", size_of_val(&f));
}

fn lines() -> PowerLines<u8> {
    let pin = |pin| Line {
        pin,
        active_low: false,
    };
    PowerLines {
        buck_boost: Some(pin(0)),
        buck: Some(pin(1)),
        select: pin(2),
        power_up: Some(pin(3)),
    }
}

#[test]
fn a_partial_start_releases_only_the_raised_lines_after_the_wait() {
    for (at, edge, done) in [(1, 2, 1u8), (3, 4, 2), (7, 14, 3)] {
        let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
        let mut pins_io = Supply::default();
        assert!(
            h.run_within(
                ms(at),
                ctrl.power_on(&mut bus, &h, &mut pins_io, lines(), &[])
            )
            .is_none()
        );
        assert_eq!(bus.transfers, 0);
        assert_eq!(pins_io.log.len(), usize::from(done));
        h.run(ctrl.power_off(&mut bus, &h, &mut pins_io, lines()))
            .unwrap();
        assert_eq!(bus.transfers, 0);
        let expected: Vec<_> = (0..done)
            .map(|p| (p, true))
            .chain((0..done).rev().map(|p| (p, false)))
            .collect();
        assert_eq!(pins_io.log, expected);
        let release = if done == 3 { 12 } else { u64::from(done) };
        assert_eq!(h.now(), Instant::ZERO + ms(edge + release));
    }
}

#[test]
fn restart_honors_the_remaining_reset_interval() {
    let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut pins_io = Supply::default();
    let pins = PowerLines {
        buck_boost: None,
        buck: None,
        power_up: None,
        ..lines()
    };
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, pins, &[]))
        .unwrap();
    let low = h.now();
    assert!(
        h.run_within(ms(2), ctrl.power_off(&mut bus, &h, &mut pins_io, pins))
            .is_none()
    );
    let transfers = bus.transfers;
    assert!(
        h.run_within(ms(7), ctrl.power_on(&mut bus, &h, &mut pins_io, pins, &[]))
            .is_none()
    );
    assert_eq!(pins_io.log, [(2, true), (2, false)]);
    assert_eq!(transfers, bus.transfers);
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, pins, &[]))
        .unwrap();
    assert_eq!(h.now().since(low), ms(20));
    assert_eq!(ctrl.state(), State::Ready);
}

#[test]
fn idle_keeps_select_and_rearms_supplies_before_tuning() {
    let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut pins_io = Supply::default();
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, lines(), &[]))
        .unwrap();
    h.run(ctrl.set_enabled(&mut bus, &h, Ldo6, true)).unwrap();
    assert_eq!(
        h.run(ctrl.suspend(&mut bus, &h, &mut pins_io, lines())),
        Err(Invalid::Busy.into())
    );
    assert_eq!(ctrl.state(), State::Ready);
    h.run(ctrl.set_enabled(&mut bus, &h, Ldo6, false)).unwrap();
    let before = h.now();
    h.run(ctrl.suspend(&mut bus, &h, &mut pins_io, lines()))
        .unwrap();
    assert_eq!(ctrl.state(), State::Suspended);
    assert_eq!(pins_io.log[4..], [(3, false), (1, false), (0, false)]);
    assert_eq!(ctrl.idle_deadline(), None);
    let transfers = bus.transfers;
    h.run(ctrl.suspend(&mut bus, &h, &mut pins_io, lines()))
        .unwrap();
    assert_eq!(transfers, bus.transfers);
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, lines(), &[]))
        .unwrap();
    assert_eq!(ctrl.state(), State::Ready);
    assert_eq!(pins_io.log[7..], [(0, true), (1, true), (3, true)]);
    assert_eq!(h.now().since(before), ms(3 + 5));
    assert!(bus.transfers > transfers);
    h.run(ctrl.suspend(&mut bus, &h, &mut pins_io, lines()))
        .unwrap();
    let transfers = bus.transfers;
    let t = h.now();
    h.run(ctrl.power_off(&mut bus, &h, &mut pins_io, lines()))
        .unwrap();
    assert_eq!(transfers, bus.transfers);
    assert_eq!(h.now().since(t), ms(10));
    assert_eq!(&pins_io.log[13..], &[(2, false)]);
}

#[test]
fn a_lost_idle_select_requires_cold_start_timing() {
    let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut pins_io = Supply::default();
    let pins = PowerLines {
        buck_boost: None,
        buck: None,
        power_up: None,
        ..lines()
    };
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, pins, &[]))
        .unwrap();
    h.run(ctrl.suspend(&mut bus, &h, &mut pins_io, pins))
        .unwrap();
    pins_io.set(2, false).unwrap();
    let at = h.now();
    h.run(ctrl.power_on(&mut bus, &h, &mut pins_io, pins, &[]))
        .unwrap();
    assert_eq!(h.now().since(at), ms(10));
    assert_eq!(pins_io.log, [(2, true), (2, false), (2, true)]);
}

#[test]
fn transitions_make_progress_with_one_ms_poll_budgets() {
    let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut pins = Supply::default();
    let start = h.now();
    for _ in 0..15 {
        if let Some(r) = h.run_within(ms(1), ctrl.power_on(&mut bus, &h, &mut pins, lines(), &[])) {
            r.unwrap();
            break;
        }
    }
    assert_eq!(ctrl.state(), State::Ready);
    assert_eq!(h.now().since(start), ms(15));
    assert_eq!(pins.log.len(), 4);
    let start = h.now();
    for _ in 0..13 {
        if let Some(r) = h.run_within(ms(1), ctrl.power_off(&mut bus, &h, &mut pins, lines())) {
            r.unwrap();
            break;
        }
    }
    assert_eq!(h.now().since(start), ms(13));
    assert_eq!(
        pins.log,
        [
            (0, true),
            (1, true),
            (2, true),
            (3, true),
            (3, false),
            (2, false),
            (1, false),
            (0, false)
        ]
    );
}

#[test]
fn lost_release_holds_the_upstream_supply_until_confirmed() {
    let (h, mut bus, mut ctrl) = setup(ModelConfig::default());
    let mut pins = Supply::default();
    h.run(ctrl.power_on(&mut bus, &h, &mut pins, lines(), &[]))
        .unwrap();
    pins.ignore = Some(2);
    assert_eq!(
        h.run(ctrl.power_off(&mut bus, &h, &mut pins, lines())),
        Err(Fault::Gpio.into())
    );
    assert!(pins.get(2).unwrap());
    assert!(pins.get(1).unwrap());
    let accesses = bus.transfers;
    pins.ignore = None;
    h.run(ctrl.power_off(&mut bus, &h, &mut pins, lines()))
        .unwrap();
    assert!(!pins.get(2).unwrap());
    assert!(!pins.get(0).unwrap());
    assert_eq!(accesses, bus.transfers);
}
