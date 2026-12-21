//! Device write protection and power votes with a real RPM regulator bank.
mod common;
#[path = "common/rails.rs"]
mod rails;

use common::{S, alloc, fill, ms, ready, ready_mcq, run_scsi, seg};
use hw::{Kind, NopHal, testing::assert_send, time::us};
use qcom_rpm_regulator::{Key, State as Provider, demand::Bank};
use rails::{PROFILE, Rig, config, rails};
use regulator::demand::Demand;
use rpm::{Set, Value};
use scsi::{Command, Sense, SenseKey};
use ufs::{
    DevQuirks, Error, Fault, Invalid, Quirks,
    maintenance::BoosterAction,
    pm::Suspended,
    service::Power,
    supplies::{Config, Policy, State, Supplies, Timeouts},
    wire::{
        desc::{desc_idn, flag_idn, query_opcode as op, query_result as code},
        power::Currents,
    },
};
use ufs_model::{Fault as Inject, ModelConfig};

const OFF: Suspended = Suspended {
    device: Power::PowerDown,
    background: false,
    booster: None,
};
const SLEEP: Suspended = Suspended {
    device: Power::Sleep,
    ..OFF
};

fn checked() -> (S, Policy) {
    let (s, c, mut q, mut dev, _, mut info) = ready(ModelConfig::default());
    info.quirks = DevQuirks::NONE;
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    let policy = s.run(path.supply_policy()).unwrap();
    (s, policy)
}

impl Rig {
    fn assert_order(&mut self, expected: &[u32]) {
        let ids: Vec<_> = self.service.sent.drain(..).map(|m| m.resource).collect();
        assert_eq!(
            ids,
            expected
                .iter()
                .map(|&id| config(id).resource)
                .collect::<Vec<_>>()
        );
    }

    fn assert_votes(&self, state: State) {
        assert_eq!(self.device.state(), state);
        assert!(!self.device.pending());
        for (id, v) in [1, 2, 3].into_iter().zip(self.device.committed()) {
            let active = matches!(state, State::Active);
            let idle = matches!(state, State::Retained) && id > 1;
            assert_eq!(v.enabled, active || idle);
            let key = |k: Key| self.service.get(Set::Active, config(id).resource, k.code());
            assert_eq!(key(Key::Enable), v.enabled.then_some(Value::Word(1)));
            assert_eq!(key(Key::Voltage), v.voltage.map(|(u, _)| Value::Word(u)));
            assert_eq!(
                key(Key::LdoMode),
                v.enabled.then_some(Value::Word(if idle { 4 } else { 7 }))
            );
            if idle {
                assert_eq!(v.load_ua, Some(1_000));
            }
        }
    }

    async fn prepare(&mut self, s: &S) {
        self.device.prepare_recovery(s).await;
        for c in &mut self.regulators {
            if c.state() != Provider::Running {
                c.restore(&mut self.service, s).await.unwrap();
            }
        }
    }

    async fn recover(&mut self, s: &S) -> ufs::Result<()> {
        let mut r = rails(&mut self.regulators);
        let mut bank = Bank::new(&mut r, &mut self.service).unwrap();
        self.device.recover(&mut bank, s).await
    }

    fn fail(&mut self, i: usize) {
        self.service.fail = Some((self.service.sent.len() + i, Kind::Device));
    }
}

#[test]
fn cold_order_and_two_wake_paths() {
    let (s, policy) = checked();
    let mut rig = Rig::new(&s, PROFILE);
    rig.assert_votes(State::Off);
    s.run(rig.activate(&s)).unwrap();
    rig.assert_votes(State::Active);
    rig.assert_order(&[1, 2, 3]);
    s.run(rig.activate(&s)).unwrap();
    for keep in [
        Suspended {
            device: Power::Active,
            ..SLEEP
        },
        Suspended {
            background: true,
            ..SLEEP
        },
        Suspended {
            booster: Some(BoosterAction::Flush),
            ..SLEEP
        },
    ] {
        s.run(rig.suspend(&s, policy, keep)).unwrap();
        rig.assert_votes(State::Active);
    }
    rig.assert_order(&[]);
    for (target, state, wake) in [
        (SLEEP, State::Retained, [2, 3, 1]),
        (OFF, State::Off, [1, 2, 3]),
    ] {
        let t = s.now();
        s.run(rig.suspend(&s, policy, target)).unwrap();
        s.run(rig.suspend(&s, policy, target)).unwrap();
        assert_eq!(s.now().since(t), ms(2));
        rig.assert_votes(state);
        rig.assert_order(&[1, 2, 3]);
        let other = if target == OFF { SLEEP } else { OFF };
        assert_eq!(
            s.run(rig.suspend(&s, policy, other)),
            Err(Error::Invalid(Invalid::SupplyState))
        );
        s.run(rig.activate(&s)).unwrap();
        rig.assert_votes(State::Active);
        rig.assert_order(&wake);
    }
}

#[test]
fn live_flag_and_unit_checks_reach_the_scsi_target() {
    let mut cfg = ModelConfig {
        lus: 2,
        lu0_blocks: 8,
        ..ModelConfig::default()
    };
    cfg.features.write_protect[0] = 1;
    cfg.features.write_protect[1] = 2;
    let (s, c, mut q, mut dev, _, info) = ready(cfg);
    assert!(!info.power_on_wp);
    let mut data = alloc(&s, 4096);
    fill(&mut data, 45);
    for enabled in [false, true, false] {
        s.with_device(|m, _| assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, enabled)));
        let mut manager = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
        let policy = s.run(manager.supply_policy()).unwrap();
        assert_eq!(policy.protected_luns(), Some(u32::from(enabled)));
        assert_eq!(
            policy.target(OFF),
            if enabled { State::Retained } else { State::Off }
        );
        let command = Command::write10(0, 1, false, 4096);
        let c = run_scsi(&s, &mut q, &command, &[seg(&data)]);
        assert_eq!(c.outcome(Quirks::NONE).is_good(), !enabled);
        if enabled {
            let (buf, n) = q.sense(c.tag);
            let sense = Sense::normalize(&buf[..n]).unwrap();
            assert_eq!(sense.sense_key, SenseKey::DataProtect);
        }
    }
}

#[test]
fn permanent_protection_does_not_require_io_retention() {
    let mut cfg = ModelConfig::default();
    cfg.features.write_protect[0] = 2;
    let (s, c, mut q, mut dev, _, info) = ready(cfg);
    s.with_device(|m, _| assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, true)));
    let mut manager = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(manager.supply_policy()).unwrap().target(OFF),
        State::Off
    );
    let mut data = alloc(&s, 4096);
    fill(&mut data, 91);
    let cmd = Command::write10(0, 1, false, 4096);
    let done = run_scsi(&s, &mut q, &cmd, &[seg(&data)]);
    let (buf, n) = q.sense(done.tag);
    assert_eq!(
        Sense::normalize(&buf[..n]).unwrap().sense_key,
        SenseKey::DataProtect
    );
}

#[test]
fn mcq_checks_lu31_and_retains_both_io_votes() {
    let mut cfg = ModelConfig {
        lus: 32,
        lu0_blocks: 1,
        ..ModelConfig::mcq()
    };
    cfg.features.write_protect[31] = 1;
    let (s, c, mut qs, mut dev, _, info) = ready_mcq(cfg, 2, 8);
    s.with_device(|m, _| assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, true)));
    let mut path = c.maintenance(&s, &mut dev, &mut qs[0], &info).unwrap();
    let policy = s.run(path.supply_policy()).unwrap();
    assert_eq!(policy.protected_luns(), Some(1 << 31));
    let mut rig = Rig::new(&s, PROFILE);
    s.run(rig.activate(&s)).unwrap();
    s.run(rig.suspend(&s, policy, OFF)).unwrap();
    rig.assert_votes(State::Retained);
}

#[test]
fn absent_index_and_unknown_code_cannot_silently_disable_io() {
    let mut cfg = ModelConfig::default();
    cfg.features.write_protect[0] = 0xff;
    let (s, c, mut q, mut dev, _, info) = ready(cfg);
    s.with_device(|m, _| {
        assert!(m.set_device_flag(flag_idn::PWR_ON_WPE, true));
        m.inject(Inject::RejectQuery {
            opcode: op::READ_DESC,
            idn: desc_idn::UNIT,
            response: code::INVALID_INDEX,
        });
    });
    let mut path = c.maintenance(&s, &mut dev, &mut q, &info).unwrap();
    assert_eq!(
        s.run(path.supply_policy()),
        Err(Error::Device(Fault::SupplyUnits {
            expected: 1,
            found: 0
        }))
    );
    assert_eq!(
        s.run(path.supply_policy()),
        Err(Error::Device(Fault::Protection {
            lun: 0,
            value: 0xff
        }))
    );
    s.with_device(|m, _| {
        m.inject(Inject::RejectQuery {
            opcode: op::READ_FLAG,
            idn: flag_idn::PWR_ON_WPE,
            response: code::INVALID_IDN,
        });
    });
    assert!(s.run(path.supply_policy()).is_err());
    let policy = Policy::retain_io(&info);
    assert_eq!(policy.protected_luns(), None);
    assert_eq!(policy.target(OFF), State::Retained);
}

#[test]
fn load_envelope_and_slots_are_checked_before_committing() {
    let attach = |cfg| Supplies::new(cfg, [Some(()); 3]);
    let mut cfg = PROFILE;
    cfg.vcc = Some(Demand::OFF);
    assert!(matches!(
        attach(cfg),
        Err(Error::Invalid(Invalid::Supplies))
    ));
    cfg.vcc = None;
    assert!(attach(cfg).is_err());
    assert_eq!(
        cfg.icc_limits(Currents {
            vcc: 20,
            ..Currents::default()
        }),
        Currents {
            vcc: 20,
            vccq: 30_000,
            vccq2: 30_000
        }
    );
    let mut cfg = PROFILE;
    cfg.vccq.as_mut().unwrap().idle_ua = 30_001;
    assert!(attach(cfg).is_err());
    let mut cfg = PROFILE;
    cfg.vccq2.as_mut().unwrap().active.voltage = Some((1200, 1100));
    assert!(attach(cfg).is_err());
    let slots = Supplies::adopt(PROFILE, [Some(()); 3], State::Active)
        .unwrap()
        .into_slots();
    assert_eq!(slots, [Some(()); 3]);
}

#[test]
fn settle_after_commit_survives_a_dropped_future() {
    let (s, policy) = checked();
    let cfg = Config {
        timeouts: Timeouts::for_host(Quirks::VCC_ON_DELAY),
        ..PROFILE
    };
    let mut rig = Rig::new(&s, cfg);
    let t = s.now();
    assert_eq!(s.run_within(us(100), rig.activate(&s)), None);
    assert!(rig.device.pending());
    assert_eq!(rig.device.state(), State::Active);
    assert_eq!(
        s.run(rig.activate(&s)),
        Err(Error::Invalid(Invalid::SupplyPending))
    );
    s.run(rig.recover(&s)).unwrap();
    assert_eq!(s.now().since(t), us(1045));
    rig.assert_votes(State::Active);
    rig.assert_order(&[1, 2, 3]);
    let t = s.now();
    assert_eq!(s.run_within(us(167), rig.suspend(&s, policy, SLEEP)), None);
    assert_eq!(rig.device.state(), State::Retained);
    assert!(rig.device.pending());
    s.run(rig.recover(&s)).unwrap();
    assert_eq!(s.now().since(t), ms(2));
    rig.assert_order(&[1, 2, 3]);
    rig.assert_votes(State::Retained);
}

#[test]
fn pre_lpm_quirk_delays_the_first_supply_change() {
    let (s, _, _, _, _, mut info) = ready(ModelConfig::default());
    info.quirks = DevQuirks::DELAY_BEFORE_LPM;
    let policy = Policy::retain_io(&info);
    let mut rig = Rig::new(&s, PROFILE);
    s.run(rig.activate(&s)).unwrap();
    rig.assert_order(&[1, 2, 3]);
    assert_eq!(s.run_within(us(1999), rig.suspend(&s, policy, SLEEP)), None);
    rig.assert_order(&[]);
    rig.assert_votes(State::Active);
    let t = s.now();
    s.run(rig.suspend(&s, policy, SLEEP)).unwrap();
    assert_eq!(s.now().since(t), ms(4));
    rig.assert_votes(State::Retained);
}

#[test]
fn cancellation_inside_each_provider_settle_restores_all_rails() {
    let (s, _) = checked();
    for pause in [us(1), us(20), us(31)] {
        let mut rig = Rig::new(&s, PROFILE);
        assert_eq!(s.run_within(pause, rig.activate(&s)), None);
        assert!(rig.device.pending());
        assert_eq!(rig.device.state(), State::Off);
        s.run(rig.prepare(&s));
        s.run(rig.recover(&s)).unwrap();
        rig.assert_votes(State::Off);
        s.run(rig.activate(&s)).unwrap();
        rig.assert_votes(State::Active);
    }
}

#[test]
fn transport_error_at_each_transition_boundary_requires_repair() {
    let (s, policy) = checked();
    for i in 0..3 {
        for target in [OFF, SLEEP] {
            let mut rig = Rig::new(&s, PROFILE);
            s.run(rig.activate(&s)).unwrap();
            rig.fail(i);
            assert_eq!(
                s.run(rig.suspend(&s, policy, target)),
                Err(Error::Device(Fault::Supply {
                    index: i,
                    kind: Kind::Device
                }))
            );
            assert!(rig.device.pending());
            assert_eq!(
                s.run(rig.suspend(&s, policy, target)),
                Err(Error::Invalid(Invalid::SupplyPending))
            );
            let t = s.now();
            s.run(rig.prepare(&s));
            assert!(s.now().since(t) >= ms(2));
            s.run(rig.recover(&s)).unwrap();
            rig.assert_votes(State::Active);
            s.run(rig.suspend(&s, policy, target)).unwrap();
            let prior = policy.target(target);
            rig.assert_votes(prior);
            rig.fail(i);
            let index = if target == OFF { i } else { [1, 2, 0][i] };
            assert_eq!(
                s.run(rig.activate(&s)),
                Err(Error::Device(Fault::Supply {
                    index,
                    kind: Kind::Device
                }))
            );
            s.run(rig.prepare(&s));
            s.run(rig.recover(&s)).unwrap();
            rig.assert_votes(prior);
        }
    }
}

#[test]
fn interrupted_rollback_keeps_already_resolved_io_slots() {
    let (s, policy) = checked();
    let mut rig = Rig::new(&s, PROFILE);
    s.run(rig.activate(&s)).unwrap();
    rig.fail(2);
    assert!(s.run(rig.suspend(&s, policy, SLEEP)).is_err());
    s.run(rig.prepare(&s));
    rig.service.sent.clear();
    rig.service.fail = None;
    assert_eq!(s.run_within(us(1), rig.recover(&s)), None);
    assert!(rig.device.pending());
    rig.assert_order(&[2, 1]);
    s.run(rig.prepare(&s));
    rig.service.sent.clear();
    rig.fail(0);
    assert!(s.run(rig.recover(&s)).is_err());
    assert!(rig.device.pending());
    rig.assert_order(&[1]);
    rig.service.fail = None;
    s.run(rig.prepare(&s));
    s.run(rig.recover(&s)).unwrap();
    rig.assert_votes(State::Active);
}

#[test]
fn supply_futures_are_send_and_bounded() {
    fn check<T: Send>(name: &str, f: &T) {
        assert_send(f);
        eprintln!("supply {name} {} bytes", size_of_val(f));
        assert!(size_of_val(f) < 4096);
    }
    let (s, policy) = checked();
    let mut rig = Rig::new(&s, PROFILE);
    let h = NopHal::new();
    let mut ports = rails(&mut rig.regulators);
    let mut bank = Bank::new(&mut ports, &mut rig.service).unwrap();
    check("activate", &rig.device.activate(&mut bank, &h));
    check("suspend", &rig.device.suspend(&mut bank, &h, policy, SLEEP));
    check("recover", &rig.device.recover(&mut bank, &h));
}
