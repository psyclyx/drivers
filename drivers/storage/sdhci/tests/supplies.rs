//! Synthetic removable SDCC socket. Actual RPM regulator controllers,
//! TLMM pull and drive fields, debounced GPIO, power IRQ and CMD11.

#[path = "common/msm.rs"]
mod common;

use common::{Ctrl, S, card_model, round_trip, socket};
use gpio::{Bias, Key as Debounce, Line, Trigger};
use hw::{
    Kind,
    time::{ms, us},
};
use qcom_rpm_regulator::{
    Config, Controller as Regulator, Generation, Key, Scope, State, Type,
    demand::{Bank, Rail, Slot},
};
use qcom_tlmm::{Controller as Pins, Mode, Pad, Pin};
use qcom_tlmm_model::TlmmModel;
use regulator::{LinearRange, demand::Demand};
use rpm::{Resource, Set, Value};
use rpm_model::Model as Service;
use sdhci::{
    Controller, Error, Fault, Invalid, PowerMode, SignalVoltage, Timing, Unsupported,
    card::{ops, pm, sd},
    msm::{
        Action, Resources, regs as r,
        supplies::{Profile, Supplies},
    },
};
use sdhci_model::{CardConfig, MsmModel, msm::Fault as Injection};
use sim::{DMA_BASE, Sim};

const RANGE: &[LinearRange] = &[LinearRange::new(1_500_000, 0, 95, 20_000)];

const fn active(uv: u32, load: u32) -> Demand {
    Demand {
        enabled: true,
        voltage: Some((uv, uv)),
        load_ua: Some(load),
    }
}
const PROFILE: Profile = Profile {
    card: active(3_300_000, 200_000),
    low: active(1_800_000, 9_000),
    high: active(3_000_000, 18_000),
    idle: [Demand::OFF; 2],
};

fn config(id: u32) -> Config {
    Config {
        resource: Resource::new(*b"ldoa", id),
        ty: Type::Ldo(Generation::Pmic5),
        enable_time: us(15),
        slew_uv_per_us: 5_000,
    }
}
fn rails(regulators: &mut [Regulator<1>; 2]) -> [Rail<'_, 1>; 2] {
    regulators.each_mut().map(|c| Rail::new(c, RANGE, 12_000))
}

#[derive(Default)]
struct Failures {
    low: bool,
    vote: Option<usize>,
    repair: bool,
}

struct Platform<'a, F> {
    h: &'a S,
    observe: F,
    regulators: [Regulator<1>; 2],
    service: Service,
    slots: [Slot; 2],
    supplies: Supplies,
    failures: Failures,
    repairs: usize,
}

impl<'a, F> Platform<'a, F> {
    fn new(h: &'a S, observe: F, profile: Profile, failures: Failures) -> Self {
        let mut service = Service::default();
        let mut regulators = [1, 2].map(|id| Regulator::new(config(id)));
        for c in &mut regulators {
            h.run(c.start(&mut service, h)).unwrap();
        }
        let slots = Bank::new(&mut rails(&mut regulators), &mut service)
            .unwrap()
            .consumers([(0, 0, Scope::Both), (1, 0, Scope::Both)])
            .unwrap();
        assert_eq!(service.sent.len(), 0);
        service.fail = failures.vote.map(|i| (i, Kind::Device));
        Self {
            h,
            observe,
            regulators,
            service,
            slots,
            supplies: Supplies::new(profile).unwrap(),
            failures,
            repairs: 0,
        }
    }

    fn value(&self, id: u32, key: Key) -> Option<Value> {
        self.service
            .get(Set::Active, config(id).resource, key.code())
    }

    fn assert_votes(&self, expected: [Demand; 2]) {
        assert!(!self.supplies.pending());
        assert_eq!(self.supplies.committed(), expected);
        for (id, vote) in [1, 2].into_iter().zip(expected) {
            assert_eq!(
                self.value(id, Key::Enable),
                vote.enabled.then_some(Value::Word(1))
            );
            assert_eq!(
                self.value(id, Key::Voltage),
                vote.voltage.map(|(uv, _)| Value::Word(uv))
            );
        }
    }
}

impl<F: FnMut(Action) -> sdhci::Result<u32>> Resources for Platform<'_, F> {
    async fn apply(&mut self, action: Action) -> sdhci::Result<u32> {
        if let Action::Power { vdd, signal } = action {
            if vdd.is_some()
                && signal == SignalVoltage::V180
                && core::mem::take(&mut self.failures.low)
            {
                self.service.fail = Some((self.service.sent.len(), Kind::Device));
            }
            let mut ports = rails(&mut self.regulators);
            let mut bank = Bank::new(&mut ports, &mut self.service).unwrap();
            self.supplies
                .apply(&mut bank, self.h, &mut self.slots, vdd, signal)
                .await?;
        }
        (self.observe)(action)
    }

    async fn recover_power(&mut self) -> sdhci::Result<()> {
        self.repairs += 1;
        if core::mem::take(&mut self.failures.repair) {
            self.service.fail = Some((self.service.sent.len(), Kind::Timeout));
        }
        for c in &mut self.regulators {
            if c.state() != State::Running {
                c.restore(&mut self.service, self.h)
                    .await
                    .map_err(|_| Fault::Resource)?;
            }
        }
        let mut ports = rails(&mut self.regulators);
        let mut bank = Bank::new(&mut ports, &mut self.service).unwrap();
        self.supplies
            .rollback(&mut bank, self.h, &mut self.slots)
            .await
    }
}

fn world() -> S {
    S::new(MsmModel::new(card_model(CardConfig::uhs(2048))), DMA_BASE)
}
fn host(
    s: &S,
    present: bool,
    failures: Failures,
) -> Ctrl<Platform<'_, impl FnMut(Action) -> sdhci::Result<u32>>> {
    let p = Platform::new(s, MsmModel::provider(s), PROFILE, failures);
    let mut c = Controller::new_msm(s.mmio(), Some(s.alloc(4096, 4096)), p, socket()).unwrap();
    c.set_card_status(present, false);
    s.run(c.add_host(s)).unwrap();
    c
}

#[test]
fn debounced_socket_cmd11_cycle_and_removal() {
    let s = world();
    let gpio = Sim::new(TlmmModel::default(), DMA_BASE);
    let mut pins = Pins::new(gpio.mmio());
    let cd = Line {
        pin: Pin::new(22).unwrap(),
        active_low: true,
    };
    let mut sense = Debounce::new(ms(5));
    let irq = pins.irq_handle();
    gpio.with_device(|m, _| m.input(cd.pin, true));
    pins.configure(cd.pin, Mode::Input, Bias::Up, 2).unwrap();
    pins.interrupt(cd.pin, Trigger::Both).unwrap();
    pins.pad(Pad::SdClk, Bias::Down, Some(12)).unwrap();
    pins.pad(Pad::SdCmd, Bias::Up, Some(8)).unwrap();
    pins.pad(Pad::SdData, Bias::Up, Some(8)).unwrap();
    let mut c = host(&s, cd.read(&pins).unwrap(), Failures::default());
    assert!(!c.card_present());
    for high in [false, true, false] {
        gpio.with_device(|m, _| m.input(cd.pin, high));
        assert!(irq.take_irq(cd.pin).unwrap());
        sense.edge(s.now());
        s.advance(ms(3));
        assert!(!c.take_card_event());
    }
    s.advance(ms(2));
    assert_eq!(sense.sample(s.now(), cd.read(&pins).unwrap()), Some(true));
    c.set_card_status(sense.pressed(), false);
    assert!(c.take_card_event());
    let mut scratch = s.alloc(512, 512);
    let mut card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    assert_eq!(card.timing, Timing::UhsSdr104);
    let p = c.platform().resources();
    p.assert_votes([PROFILE.card, PROFILE.low]);
    assert_eq!(p.value(1, Key::LdoMode), Some(Value::Word(7)));
    assert_eq!(p.value(2, Key::LdoMode), Some(Value::Word(4)));
    let messages = &p.service.sent;
    let tail = &messages[messages.len() - 3..];
    assert_eq!(
        tail.iter().map(|m| m.resource).collect::<Vec<_>>(),
        [1, 2, 2].map(|id| config(id).resource)
    );
    assert_eq!(p.repairs, 0);
    round_trip(&s, &mut c, &card);
    s.run(c.suspend_card(&s, &mut card, &mut scratch, pm::Mode::Cycle))
        .unwrap();
    c.platform().resources().assert_votes(PROFILE.idle);
    s.run(c.resume_card(&s, &mut card, &mut scratch)).unwrap();
    c.platform()
        .resources()
        .assert_votes([PROFILE.card, PROFILE.low]);
    round_trip(&s, &mut c, &card);
    gpio.with_device(|m, _| m.input(cd.pin, true));
    assert!(irq.take_irq(cd.pin).unwrap());
    sense.edge(s.now());
    s.advance(ms(5));
    assert_eq!(sense.sample(s.now(), cd.read(&pins).unwrap()), Some(false));
    c.set_card_status(sense.pressed(), false);
    assert!(c.take_card_event());
    assert!(matches!(
        s.run(ops::send_status(&mut c, &s, card.rca)),
        Err(Error::Device(Fault::NoCard))
    ));
    s.run(c.remove_host(&s)).unwrap();
    c.platform().resources().assert_votes(PROFILE.idle);
    pins.mask(cd.pin).unwrap();
    for pad in [Pad::SdClk, Pad::SdCmd, Pad::SdData] {
        pins.pad(pad, Bias::Down, Some(2)).unwrap();
    }
}

#[test]
fn rejected_io_transition_reverts_and_restarts_at_high_voltage() {
    let s = world();
    let mut c = host(
        &s,
        true,
        Failures {
            low: true,
            ..Failures::default()
        },
    );
    let mut scratch = s.alloc(512, 512);
    let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    assert_eq!(c.ios().signal_voltage, SignalVoltage::V330);
    let p = c.platform().resources();
    p.assert_votes([PROFILE.card, PROFILE.high]);
    assert_eq!(p.repairs, 1);
    s.with_device(|m, _| assert!(m.acks().contains(&r::IO_FAIL)));
    round_trip(&s, &mut c, &card);
    s.run(c.remove_host(&s)).unwrap();
    c.platform().resources().assert_votes(PROFILE.idle);
}

#[test]
fn bus_failure_acknowledged_only_after_restoration() {
    for vote in 0..4 {
        let s = world();
        let mut c = host(
            &s,
            true,
            Failures {
                vote: Some(vote),
                ..Failures::default()
            },
        );
        let turning_off = vote >= 2;
        if turning_off {
            s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
        }
        let mode = if turning_off {
            PowerMode::Off
        } else {
            PowerMode::Up
        };
        let err = s.run(c.set_power(&s, mode, 21)).unwrap_err();
        assert_eq!(
            err,
            Error::Device(Fault::Supply {
                index: u8::from(vote % 2 == 1),
                kind: Kind::Device
            })
        );
        assert!(!c.platform().power_pending());
        assert_eq!(c.platform().powered(), turning_off);
        assert!(c.platform().needs_power_reset());
        assert_eq!(
            s.run(c.set_power(&s, mode, 21)),
            Err(Invalid::PowerReset.into())
        );
        let p = c.platform().resources();
        p.assert_votes(if turning_off {
            [PROFILE.card, PROFILE.high]
        } else {
            PROFILE.idle
        });
        assert_eq!(p.repairs, 1);
        s.with_device(|m, _| assert_eq!(m.acks().last(), Some(&r::BUS_FAIL)));
        s.run(c.reset_core(&s)).unwrap();
        assert!(!c.platform().needs_power_reset());
        c.platform().resources().assert_votes(PROFILE.idle);
        s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
        s.run(c.remove_host(&s)).unwrap();
        c.platform().resources().assert_votes(PROFILE.idle);
    }
}

#[test]
fn recoverable_transport_failure_leaves_ack_pending() {
    let s = world();
    let mut c = host(
        &s,
        true,
        Failures {
            vote: Some(1),
            repair: true,
            ..Failures::default()
        },
    );
    assert_eq!(
        s.run(c.set_power(&s, PowerMode::Up, 21)),
        Err(Fault::Resource.into())
    );
    assert!(c.platform().power_pending());
    assert!(c.platform().resources().supplies.pending());
    s.with_device(|m, _| {
        assert_eq!(m.acks().len(), 0);
        assert_eq!(m.word(r::PWRCTL_STATUS), 0);
    });
    assert_eq!(s.run(c.remove_host(&s)), Err(Invalid::PowerPending.into()));
    s.run(c.retry_power(&s)).unwrap();
    assert_eq!(c.platform().resources().repairs, 2);
    c.platform()
        .resources()
        .assert_votes([PROFILE.card, PROFILE.high]);
    s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_SUCCESS]));
    s.run(c.remove_host(&s)).unwrap();
    c.platform().resources().assert_votes(PROFILE.idle);
}

#[test]
fn cancellation_during_settling_rolls_back_and_replays_both_rails() {
    for pause in [us(1), us(19)] {
        let s = world();
        let mut c = host(&s, true, Failures::default());
        assert_eq!(
            s.run_within(pause, c.set_power(&s, PowerMode::Up, 21)),
            None
        );
        assert!(c.platform().power_pending());
        let p = c.platform().resources();
        assert!(p.supplies.pending());
        assert_eq!(p.supplies.committed(), PROFILE.idle);
        assert_eq!(p.service.sent.len(), if pause == us(1) { 1 } else { 2 });
        assert_eq!(
            s.run(c.set_power(&s, PowerMode::Up, 21)),
            Err(Invalid::PowerPending.into())
        );
        assert_eq!(
            s.run(ops::send_status(&mut c, &s, 1)),
            Err(Invalid::PowerPending.into())
        );
        s.with_device(|m, _| {
            assert_eq!(m.word(r::PWRCTL_STATUS), 0);
            assert_eq!(m.acks().len(), 0);
        });
        s.run(c.retry_power(&s)).unwrap();
        s.run(c.retry_power(&s)).unwrap();
        assert!(!c.platform().power_pending());
        assert!(c.platform().powered());
        assert_eq!(c.platform().resources().repairs, 1);
        c.platform()
            .resources()
            .assert_votes([PROFILE.card, PROFILE.high]);
        s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_SUCCESS]));
        s.run(c.remove_host(&s)).unwrap();
        c.platform().resources().assert_votes(PROFILE.idle);
    }
}

#[test]
fn card_removal_during_interrupted_bus_on_prevents_reenergizing() {
    let s = world();
    let mut c = host(&s, true, Failures::default());
    assert_eq!(
        s.run_within(us(19), c.set_power(&s, PowerMode::Up, 21)),
        None
    );
    c.set_card_status(false, false);
    assert_eq!(s.run(c.retry_power(&s)), Err(Fault::NoCard.into()));
    assert!(!c.platform().power_pending());
    c.platform().resources().assert_votes(PROFILE.idle);
    s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_FAIL]));
    s.run(c.remove_host(&s)).unwrap();
}

#[test]
fn power_off_after_an_interrupted_power_up_releases_live_votes() {
    for ejected in [false, true] {
        let s = world();
        let mut c = host(&s, true, Failures::default());
        assert!(
            s.run_within(us(19), ops::power_up(&mut c, &s, 1 << 21))
                .is_none()
        );
        assert!(c.platform().power_pending());
        assert_eq!(
            s.run(ops::power_off(&mut c, &s)),
            Err(Invalid::PowerPending.into())
        );
        s.run(c.retry_power(&s)).unwrap();
        assert!(c.platform().powered());
        // The interrupted set_ios never published its new ios record.
        assert_eq!(c.ios().power_mode, PowerMode::Off);
        if ejected {
            c.set_card_status(false, false);
            c.set_card_status(true, false);
        }
        s.run(ops::power_off(&mut c, &s)).unwrap();
        assert!(!c.platform().powered());
        c.platform().resources().assert_votes(PROFILE.idle);
        let mut scratch = s.alloc(512, 512);
        let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
        round_trip(&s, &mut c, &card);
    }
}

#[test]
fn interrupted_bus_off_cannot_leave_a_false_on_record() {
    let s = world();
    let mut c = host(&s, true, Failures::default());
    let mut scratch = s.alloc(512, 512);
    let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    s.with_device(|m, _| m.inject(Injection::Power(r::BUS_OFF)));
    assert!(s.run_within(us(2), ops::power_off(&mut c, &s)).is_none());
    assert!(c.platform().power_pending());
    s.with_device(|m, _| {
        m.clear_faults();
        m.power_request(r::BUS_OFF);
    });
    s.run(c.retry_power(&s)).unwrap();
    assert!(!c.platform().powered());
    assert_eq!(c.ios().power_mode, PowerMode::On);
    assert_eq!(
        s.run(ops::power_up(&mut c, &s, 1 << 21)),
        Err(Invalid::CardPower.into())
    );
    assert_eq!(
        s.run(ops::send_status(&mut c, &s, card.rca)),
        Err(Invalid::CardPower.into())
    );
    s.run(ops::power_off(&mut c, &s)).unwrap();
    let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
    round_trip(&s, &mut c, &card);
}

#[test]
fn powered_removal_rejects_stale_votes_after_reinsertion() {
    for io in [false, true] {
        let s = world();
        let mut c = host(&s, true, Failures::default());
        if io {
            s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
            assert!(
                s.run_within(
                    us(8),
                    c.start_signal_voltage_switch(&s, SignalVoltage::V180)
                )
                .is_none()
            );
        } else {
            assert!(
                s.run_within(us(19), c.set_power(&s, PowerMode::Up, 21))
                    .is_none()
            );
        }
        assert!(c.platform().power_pending());
        c.set_card_status(false, false);
        c.set_card_status(true, false);
        assert_eq!(s.run(c.retry_power(&s)), Err(Fault::CardChanged.into()));
        assert!(!c.platform().power_pending());
        if io {
            c.platform()
                .resources()
                .assert_votes([PROFILE.card, PROFILE.high]);
            s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_SUCCESS, r::IO_FAIL]));
        } else {
            c.platform().resources().assert_votes(PROFILE.idle);
            s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_FAIL]));
        }
        s.run(c.remove_host(&s)).unwrap();
        c.platform().resources().assert_votes(PROFILE.idle);
        s.run(c.add_host(&s)).unwrap();
        let mut scratch = s.alloc(512, 512);
        let card = s.run(sd::attach(&mut c, &s, &mut scratch)).unwrap();
        round_trip(&s, &mut c, &card);
    }
}

#[test]
fn host_removal_during_canceled_vote_still_releases_all_supplies() {
    for io in [false, true] {
        let s = world();
        let mut c = host(&s, true, Failures::default());
        if io {
            s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
            assert_eq!(
                s.run_within(
                    us(8),
                    c.start_signal_voltage_switch(&s, SignalVoltage::V180)
                ),
                None
            );
        } else {
            assert_eq!(
                s.run_within(us(19), c.set_power(&s, PowerMode::Up, 21)),
                None
            );
        }
        s.with_device(|m, _| m.vanish());
        assert_eq!(s.run(c.retry_power(&s)), Err(Error::Gone));
        assert!(c.is_dead());
        s.run(c.remove_host(&s)).unwrap();
        assert!(!c.platform().powered());
        assert!(!c.platform().power_pending());
        c.platform().resources().assert_votes(PROFILE.idle);
    }
}

#[test]
fn canceled_irq_preserves_new_status_during_voltage_ramp() {
    let s = world();
    let mut c = host(&s, true, Failures::default());
    s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
    let handle = c.power_irq_handle();
    s.with_device(|m, _| m.power_request(r::IO_LOW));
    let event = handle.take_irq().unwrap();
    assert_eq!(s.run_within(us(30), c.on_power_irq(&s, event)), None);
    s.with_device(|m, _| {
        assert_eq!(m.word(r::PWRCTL_STATUS), 0);
        assert_eq!(m.word(r::PWRCTL_MASK), 0);
        m.power_request(r::IO_HIGH);
    });
    // Cancel the first attempt to restore high signalling, too.
    assert_eq!(s.run_within(us(1), c.retry_power(&s)), None);
    s.run(c.on_power_irq(&s, event)).unwrap();
    assert_eq!(c.platform().resources().repairs, 2);
    c.platform()
        .resources()
        .assert_votes([PROFILE.card, PROFILE.low]);
    assert_eq!(c.ios().signal_voltage, SignalVoltage::V180);
    s.with_device(|m, _| {
        assert_eq!(m.acks(), [r::BUS_SUCCESS, r::IO_SUCCESS]);
        assert_eq!(m.word(r::PWRCTL_STATUS), r::IO_HIGH);
        assert!(m.power_irq());
    });
    let high = handle.take_irq().unwrap();
    s.run(c.on_power_irq(&s, high)).unwrap();
    c.platform()
        .resources()
        .assert_votes([PROFILE.card, PROFILE.high]);
    assert_eq!(c.ios().signal_voltage, SignalVoltage::V330);
    s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_SUCCESS, r::IO_SUCCESS, r::IO_SUCCESS]));
    s.run(c.remove_host(&s)).unwrap();
}

#[test]
fn cancellation_when_waiting_for_irq_or_clear_does_not_repeat_the_host_write() {
    for stuck in [false, true] {
        let s = world();
        let mut c = host(&s, true, Failures::default());
        s.with_device(|m, _| {
            m.inject(if stuck {
                Injection::Clear
            } else {
                Injection::Power(r::BUS_ON)
            });
        });
        assert_eq!(
            s.run_within(us(2), c.set_power(&s, PowerMode::Up, 21)),
            None
        );
        assert!(c.platform().power_pending());
        assert!(!c.platform().resources().supplies.pending());
        s.with_device(|m, _| {
            assert_eq!(m.acks().len(), 0);
            m.clear_faults();
            if !stuck {
                m.power_request(r::BUS_ON);
            }
        });
        s.run(c.retry_power(&s)).unwrap();
        assert_eq!(
            probe::query::count_writes(&s.records(), sdhci::regs::POWER_CONTROL.offset),
            1
        );
        c.platform()
            .resources()
            .assert_votes([PROFILE.card, PROFILE.high]);
        s.with_device(|m, _| assert_eq!(m.acks(), [r::BUS_SUCCESS]));
        s.run(c.remove_host(&s)).unwrap();
    }
}

#[test]
fn validation_and_retention_votes_are_independent_of_host_ocr() {
    for invalid in [
        Profile {
            card: Demand::OFF,
            ..PROFILE
        },
        Profile {
            low: PROFILE.high,
            high: PROFILE.low,
            ..PROFILE
        },
        Profile {
            idle: [Demand::OFF, active(0, 0)],
            ..PROFILE
        },
    ] {
        assert!(matches!(
            Supplies::new(invalid),
            Err(Error::Invalid(Invalid::Supplies))
        ));
    }
    let idle = [active(3_300_000, 1_000), active(1_800_000, 2_000)];
    let profile = Profile { idle, ..PROFILE };
    assert_eq!(
        Supplies::adopt(profile, None, SignalVoltage::V180)
            .unwrap()
            .committed(),
        idle
    );
    let s = world();
    let mut p = Platform::new(&s, MsmModel::provider(&s), profile, Failures::default());
    let power = |vdd, signal| Action::Power { vdd, signal };
    assert_eq!(
        s.run(p.apply(power(Some(32), SignalVoltage::V330))),
        Err(Invalid::Vdd(32).into())
    );
    assert_eq!(
        s.run(p.apply(power(Some(21), SignalVoltage::V120))),
        Err(Unsupported::SignalVoltage.into())
    );
    assert_eq!(p.service.sent.len(), 0);
    s.run(p.apply(power(Some(21), SignalVoltage::V330)))
        .unwrap();
    assert_eq!(
        s.run(p.apply(power(Some(17), SignalVoltage::V330))),
        Err(Invalid::Vdd(17).into())
    );
    p.assert_votes([PROFILE.card, PROFILE.high]);
    s.run(p.apply(power(None, SignalVoltage::V180))).unwrap();
    p.assert_votes(idle);
    let count = p.service.sent.len();
    s.run(p.apply(power(None, SignalVoltage::V180))).unwrap();
    assert_eq!(p.service.sent.len(), count);
    assert_eq!(p.value(1, Key::LdoMode), Some(Value::Word(4)));
    assert_eq!(p.value(2, Key::LdoMode), Some(Value::Word(4)));
}

#[test]
fn interrupted_release_after_removal_can_restore_a_retention_profile() {
    let s = world();
    let idle = [Demand::OFF, active(1_800_000, 1_000)];
    let profile = Profile { idle, ..PROFILE };
    let p = Platform::new(&s, MsmModel::provider(&s), profile, Failures::default());
    let mut c = Controller::new_msm(s.mmio(), Some(s.alloc(4096, 4096)), p, socket()).unwrap();
    c.set_card_status(true, false);
    s.run(c.add_host(&s)).unwrap();
    s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
    s.with_device(|m, _| m.vanish());
    assert_eq!(
        s.run(c.start_signal_voltage_switch(&s, SignalVoltage::V180)),
        Err(Error::Gone)
    );
    assert_eq!(s.run_within(us(1), c.remove_host(&s)), None);
    assert!(c.platform().power_pending());
    s.run(c.retry_power(&s)).unwrap();
    s.run(c.remove_host(&s)).unwrap();
    assert!(!c.platform().power_pending());
    c.platform().resources().assert_votes(idle);
    assert_eq!(c.platform().resources().repairs, 1);
}

#[test]
fn voltage_acknowledgement_precedes_pad_switch_and_unmask() {
    use probe::query::find_write;
    let s = world();
    let mut c = host(&s, true, Failures::default());
    s.run(c.set_power(&s, PowerMode::Up, 21)).unwrap();
    let first = s.records().len();
    s.run(c.start_signal_voltage_switch(&s, SignalVoltage::V180))
        .unwrap();
    let trace = s.records();
    let log = &trace[first..];
    let clear = find_write(log, r::PWRCTL_CLEAR.offset, |v| v == u64::from(r::IO_LOW)).unwrap();
    let ack = find_write(log, r::PWRCTL_CTL.offset, |v| v == u64::from(r::IO_SUCCESS)).unwrap();
    let pad = find_write(log, r::VENDOR_SPEC.offset, |v| {
        v & u64::from(r::PAD_LOW) != 0
    })
    .unwrap();
    let unmask = find_write(log, r::PWRCTL_MASK.offset, |v| v == u64::from(r::POWER)).unwrap();
    assert!(clear < ack && ack < pad && pad < unmask);
    s.run(c.remove_host(&s)).unwrap();
}

#[test]
fn supply_votes_are_send_and_bounded() {
    use core::mem::size_of_val;
    use hw::{NopHal, testing::assert_send};
    let mut service = Service::default();
    let mut regulators = [1, 2].map(|id| Regulator::new(config(id)));
    let mut ports = rails(&mut regulators);
    let mut bank = Bank::new(&mut ports, &mut service).unwrap();
    let mut slots = bank
        .consumers([(0, 0, Scope::Both), (1, 0, Scope::Both)])
        .unwrap();
    let h = NopHal::new();
    let mut supplies = Supplies::new(PROFILE).unwrap();
    let apply = supplies.apply(&mut bank, &h, &mut slots, Some(21), SignalVoltage::V330);
    assert_send(&apply);
    let apply_size = size_of_val(&apply);
    drop(apply);
    let rollback = supplies.rollback(&mut bank, &h, &mut slots);
    assert_send(&rollback);
    let rollback_size = size_of_val(&rollback);
    drop(rollback);
    eprintln!("SDCC RPM votes {apply_size}, rollback {rollback_size}");
    assert!(apply_size.max(rollback_size) < 2048);
}
