//! Health and recovery: the health poll's escalations and Linux's
//! recovery ladder against the model's firmware.

mod common;

use core::time::Duration;

use common::*;
use hw::Kind;
use hw::time::ms;
use mlx5::ctrl::{Config, Recovery, State};
use mlx5::health::{Escalation, HealthInfo, Sensor};
use mlx5::regs::{health_synd, nic_interface};
use mlx5::{Error, Fault};
use mlx5_model::{Fault as MFault, ModelConfig};

#[test]
fn a_reset_for_recovery_syndrome_is_recovered_by_a_firmware_reset() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut health = ctrl.health_monitor();
    let p = health.poll(ctrl.mmio(), sim.now());
    assert_eq!(p.escalation, Escalation::None);
    assert_eq!(p.next, sim.now() + Duration::from_secs(2));
    sim.with_device(|m, _| {
        m.inject(MFault::Health {
            synd: health_synd::FW_INTERNAL_ERR,
            rfr: true,
        });
    });
    let p = health.poll(ctrl.mmio(), sim.now());
    assert_eq!(
        p.escalation,
        Escalation::Recover {
            sensor: Sensor::FwSyndRfr
        }
    );
    let info = HealthInfo::read(ctrl.mmio());
    assert_eq!((info.synd, info.rfr, info.severity), (1, true, 3));
    sim.run(ctrl.recover(&sim, Sensor::FwSyndRfr))
        .expect("recover");
    assert_eq!(ctrl.state(), State::New);
    assert_eq!(ctrl.pool().lent(), 0);
    assert_eq!(ctrl.pages_given(), 0);
    sim.with_device(|m, _| {
        assert_eq!(m.nic_interface(), nic_interface::DISABLED);
        assert!(!m.is_enabled());
    });
    assert!(
        sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Issuing FW Reset"))
    );
    // reload
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Initialized);
    assert_eq!(ctrl.pages_given(), 52);
    let mut health = ctrl.health_monitor();
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::None
    );
}

#[test]
fn a_stopped_heartbeat_is_reported_once() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut health = ctrl.health_monitor();
    let mut seen = Vec::new();
    for i in 0..6 {
        if i == 1 {
            sim.with_device(|m, _| m.inject(MFault::StopHeartbeat));
        }
        let p = health.poll(ctrl.mmio(), sim.now());
        seen.push(p.escalation);
        sim.advance_to(p.next);
    }
    let reports = seen
        .iter()
        .filter(|e| matches!(e, Escalation::Report { missed: true, .. }))
        .count();
    assert_eq!(reports, 1, "{seen:?}");
}

#[test]
fn a_syndrome_without_rfr_is_a_report() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let mut health = ctrl.health_monitor();
    sim.with_device(|m, _| {
        m.inject(MFault::Health {
            synd: health_synd::HIGH_TEMP_ERR,
            rfr: false,
        });
    });
    sim.advance(ms(100));
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::Report {
            synd: health_synd::HIGH_TEMP_ERR,
            missed: false
        }
    );
    sim.advance(ms(100));
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::None
    );
}

#[test]
fn the_firmware_taking_the_interface_fails_a_command_and_recovers() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(MFault::CmdDrop {
            opcode: mlx5::wire::ifc::opcode::ALLOC_PD,
        });
        m.inject(MFault::NicInterface(nic_interface::DISABLED as u8));
    });
    let e = sim.run(ctrl.create_eth_resources(&sim)).unwrap_err();
    assert_eq!(
        e,
        Error::Device(Fault::NicInterface {
            state: nic_interface::DISABLED as u8
        })
    );
    assert_eq!(ctrl.state(), State::Failed);
    let mut health = ctrl.health_monitor();
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::Recover {
            sensor: Sensor::NicDisabled
        }
    );
    sim.run(ctrl.recover(&sim, Sensor::NicDisabled)).unwrap();
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.state(), State::Initialized);
}

#[test]
fn without_the_software_reset_recovery_only_waits() {
    let (sim, mut ctrl) = world_with(
        ModelConfig::default(),
        Config {
            recovery: Recovery::NoSoftwareReset,
            ..fast()
        },
    );
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| {
        m.inject(MFault::Health {
            synd: health_synd::FW_INTERNAL_ERR,
            rfr: true,
        });
    });
    sim.run(ctrl.recover(&sim, Sensor::FwSyndRfr)).unwrap();
    assert!(
        !sim.logs()
            .iter()
            .any(|(_, l)| l.contains("Issuing FW Reset"))
    );
    assert!(
        sim.events()
            .iter()
            .any(|e| e.contains("NicDisabled") && e.contains("ignored")),
        "{:?}",
        sim.events()
    );
}

#[test]
fn a_device_gone_for_good_ends_recovery_gone() {
    let (sim, mut ctrl) = world_with(ModelConfig::default(), fast());
    bring_up(&sim, &mut ctrl);
    sim.with_device(|m, _| m.vanish());
    let mut health = ctrl.health_monitor();
    assert_eq!(
        health.poll(ctrl.mmio(), sim.now()).escalation,
        Escalation::Recover {
            sensor: Sensor::PciCommErr
        }
    );
    let e = sim.run(ctrl.recover(&sim, Sensor::PciCommErr)).unwrap_err();
    assert_eq!(e.kind(), Kind::Gone);
    assert_eq!(ctrl.state(), State::Failed);
    assert_eq!(ctrl.pool().lent(), 0);
}
