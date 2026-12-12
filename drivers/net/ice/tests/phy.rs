//! PHY configuration at link setup (`ice_init_link()`,
//! `ice_init_phy_user_cfg()`, `ice_phy_cfg()`, `ice_set_link()`): the
//! model keeps the link down until a configuration enables it.

mod common;

use common::*;
use ice::ctrl::{LinkEvent, LinkPolicy, LinkSetup};
use ice::error::{Error, Fault};
use ice::wire::aq::{Version, opc};
use ice::wire::link::Speed;
use ice::wire::phy::{self, FcMode, FecMode, ena, fec};
use ice_model::{Fault as MFault, IceModel, ModelConfig};
use libie::AqRc;

/// Bring-up with a queue pair, the misc vector and link events: the link
/// is not configured yet.
fn ready(cfg: ModelConfig, c: &ice::ctrl::Config) -> (S, Ice) {
    let (sim, mut ctrl) = world_with(cfg, *c);
    bring_up(&sim, &mut ctrl);
    let _q = queue_pair(&sim, &mut ctrl, 0);
    ctrl.enable_misc_irq(0).unwrap();
    sim.run(ctrl.enable_link_events(&sim)).unwrap();
    (sim, ctrl)
}

fn port(sim: &S) -> (u64, u64) {
    sim.with_device(|m: &mut IceModel, _| m.config().port_phy_types())
}

#[test]
fn the_link_waits_for_a_phy_configuration() {
    let m = ModelConfig::default();
    let (sim, mut ctrl) = ready(m.clone(), &config(&m));
    assert_eq!(wait_link(&sim, &mut ctrl), LinkEvent::NoChange);
    let setup = sim.run(ctrl.configure_link(&sim, true)).unwrap();
    let LinkSetup::Configured(c) = setup else {
        panic!("{setup:?}");
    };
    assert!(c.caps & ena::LINK != 0 && c.caps & ena::AUTO_LINK_UPDT != 0);
    assert_eq!((c.phy_type_low, c.phy_type_high), port(&sim));
    // flow control and FEC from the capabilities
    assert_eq!(c.caps & (ena::TX_PAUSE | ena::RX_PAUSE), 3);
    assert!(c.caps & ena::AUTO_FEC != 0);
    assert!(ctrl.detected().phy.nvm_phy_type.is_some());
    assert!(matches!(
        wait_link(&sim, &mut ctrl),
        LinkEvent::Up {
            speed: Some(Speed::G25)
        }
    ));
    assert_eq!(ctrl.detected().link.pause(), (true, true));
    // the same request again: the active configuration matches
    assert_eq!(
        sim.run(ctrl.configure_link(&sim, true)).unwrap(),
        LinkSetup::Unchanged
    );
    assert_eq!(sim.with_device(|m, _| m.phy_cfgs()), 1);
}

#[test]
fn the_link_follows_set_link() {
    let (sim, mut ctrl, _tx, _rx, _b) = live(ModelConfig::default());
    sim.run(ctrl.set_link(&sim, false)).unwrap();
    assert_eq!(ctrl.service(&sim).unwrap().link, LinkEvent::Down);
    assert!(!sim.with_device(|m, _| m.link_enabled()));
    sim.run(ctrl.set_link(&sim, true)).unwrap();
    assert!(matches!(wait_link(&sim, &mut ctrl), LinkEvent::Up { .. }));
    // and the configuration with the link disabled
    let s = sim.run(ctrl.phy_cfg(&sim, false)).unwrap();
    assert!(matches!(s, LinkSetup::Configured(c) if c.caps & ena::LINK == 0));
    assert_eq!(ctrl.service(&sim).unwrap().link, LinkEvent::Down);
}

#[test]
fn restarting_without_a_configuration_is_refused() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let e = sim.run(ctrl.set_link(&sim, true)).unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            opcode: opc::RESTART_AN,
            rc: AqRc::Einval
        })
    ));
}

#[test]
fn speeds_the_partner_lacks_keep_the_link_down() {
    let m = ModelConfig::default();
    let mut c = config(&m);
    c.link = LinkPolicy {
        speeds: Speed::G10.bit(),
        ..LinkPolicy::LINUX
    };
    let (sim, mut ctrl) = ready(m.clone(), &c);
    let LinkSetup::Configured(cfg) = sim.run(ctrl.configure_link(&sim, true)).unwrap() else {
        panic!("not configured");
    };
    let (lo, _) = phy::phy_types_for_speeds(Speed::G10.bit());
    assert_eq!(cfg.phy_type_low & !lo, 0);
    assert_ne!(cfg.phy_type_low, 0);
    assert_eq!(wait_link(&sim, &mut ctrl), LinkEvent::NoChange);
    // a speed the port does not have at all: every type it has
    let mut c = config(&m);
    c.link.speeds = Speed::G200.bit();
    let (sim, mut ctrl) = ready(m, &c);
    let LinkSetup::Configured(cfg) = sim.run(ctrl.configure_link(&sim, true)).unwrap() else {
        panic!("not configured");
    };
    assert_eq!((cfg.phy_type_low, cfg.phy_type_high), port(&sim));
    assert!(matches!(wait_link(&sim, &mut ctrl), LinkEvent::Up { .. }));
}

#[test]
fn fec_and_flow_control_requests() {
    let m = ModelConfig::default();
    let mut c = config(&m);
    c.link = LinkPolicy {
        fec: Some(FecMode::Rs),
        fc: Some(FcMode::None),
        ..LinkPolicy::LINUX
    };
    let (sim, mut ctrl) = ready(m, &c);
    let LinkSetup::Configured(cfg) = sim.run(ctrl.configure_link(&sim, true)).unwrap() else {
        panic!("not configured");
    };
    assert_eq!(
        cfg.link_fec_opt,
        fec::RS_CLAUSE91_EN | fec::RS_528_REQ | fec::RS_544_REQ
    );
    assert_eq!(cfg.caps & (ena::TX_PAUSE | ena::RX_PAUSE), 0);
    assert!(matches!(wait_link(&sim, &mut ctrl), LinkEvent::Up { .. }));
    assert_eq!(ctrl.detected().link.pause(), (false, false));
    let user = ctrl.detected().phy.user.unwrap().1;
    assert_eq!((user.fec, user.fc), (FecMode::Rs, FcMode::None));
}

#[test]
fn a_fec_request_the_port_cannot_do_falls_back() {
    // a port with only the BASE-R ability
    let m = ModelConfig {
        fec_options: fec::KR_40G_KR4_EN | fec::KR_CLAUSE74_EN | fec::KR_40G_KR4_REQ | fec::KR_REQ,
        ..ModelConfig::default()
    };
    let mut c = config(&m);
    c.link.fec = Some(FecMode::Rs);
    let (sim, mut ctrl) = ready(m.clone(), &c);
    let LinkSetup::Configured(cfg) = sim.run(ctrl.configure_link(&sim, true)).unwrap() else {
        panic!("not configured");
    };
    assert_eq!(cfg.link_fec_opt, m.fec_options);
    assert!(cfg.caps & ena::AUTO_FEC != 0);
}

#[test]
fn no_media_turns_the_link_off() {
    let m = ModelConfig {
        media: false,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = ready(m.clone(), &config(&m));
    assert_eq!(
        sim.run(ctrl.configure_link(&sim, true)).unwrap(),
        LinkSetup::NoMedia
    );
    assert!(sim.with_device(|m, _| m.commands().contains(&opc::RESTART_AN)));
    assert!(matches!(
        sim.run(ctrl.phy_cfg(&sim, true)).unwrap_err(),
        Error::Device(Fault::NoMedia)
    ));
    // plug a module: configure again
    sim.with_device(|m, cx| m.set_media(cx, true));
    assert!(matches!(
        sim.run(ctrl.configure_link(&sim, true)).unwrap(),
        LinkSetup::Configured(_)
    ));
    assert!(matches!(wait_link(&sim, &mut ctrl), LinkEvent::Up { .. }));
}

#[test]
fn newer_firmware_reports_its_default_configuration() {
    let m = ModelConfig {
        fw: Some(Version {
            api_major: 1,
            api_minor: 7,
            api_patch: 3,
            ..Version::default()
        }),
        ..ModelConfig::e830()
    };
    let (sim, mut ctrl) = ready(m.clone(), &config(&m));
    assert!(ctrl.fw_reports_default_cfg());
    assert!(matches!(
        sim.run(ctrl.configure_link(&sim, true)).unwrap(),
        LinkSetup::Configured(_)
    ));
    // lenient mode: link override is supported and the module is not strict
    assert!(ctrl.detected().phy.lenient);
    assert!(matches!(
        wait_link(&sim, &mut ctrl),
        LinkEvent::Up {
            speed: Some(Speed::G100)
        }
    ));
    let (_, ctrl) = world(ModelConfig::default());
    assert!(!ctrl.fw_reports_default_cfg());
}

#[test]
fn manageability_owning_the_link_is_not_an_error() {
    let m = ModelConfig::default();
    let (sim, mut ctrl) = ready(m.clone(), &config(&m));
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::SET_PHY_CFG,
            rc: AqRc::Emode,
        });
    });
    assert!(matches!(
        sim.run(ctrl.configure_link(&sim, true)).unwrap(),
        LinkSetup::Configured(_)
    ));
    sim.with_device(|m, _| {
        m.clear_faults();
        m.inject(MFault::Command {
            opcode: opc::SET_PHY_CFG,
            rc: AqRc::Eio,
        });
    });
    let e = sim.run(ctrl.phy_cfg(&sim, false)).unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            opcode: opc::SET_PHY_CFG,
            rc: AqRc::Eio
        })
    ));
}
