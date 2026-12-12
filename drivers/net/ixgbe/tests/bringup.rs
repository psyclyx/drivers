//! Attach, reset, NVM, PHY/module identification and link, per MAC
//! generation, against the model.

mod common;

use common::*;
use eth::Speed;
use hw::error::Kind;
use ixgbe::ctrl::{LinkEvent, State};
use ixgbe::phy::PhyType;
use ixgbe::wire::sfp::{SfpKind, SfpVendor};
use ixgbe::{Error, Fault, MacType, Unsupported};
use ixgbe_model::{Fault as MF, ModelConfig};

#[test]
fn sfp_82599_brings_up_10g_with_the_module_init_sequence() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    assert_eq!(ctrl.info().mac, MacType::I82599);
    let mac = bring_up(&sim, &mut ctrl);
    assert_eq!(mac, MAC);
    assert_eq!(ctrl.state(), State::Reset);
    let m = ctrl.phy().sfp.expect("module identified at reset");
    assert_eq!(
        (m.kind, m.vendor, m.sfp_type()),
        (Some(SfpKind::SrLr), SfpVendor::Intel, 5)
    );
    assert!(m.multispeed);
    assert_eq!(ctrl.phy().kind, PhyType::Sfp);
    // The SR/LR init sequence went to CORECTL.
    let words = sim.with_device(|m, _| m.take_corectl());
    assert_eq!(words, ixgbe_model::SEQ_SRLR_WORDS);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert_eq!(
        ev,
        LinkEvent::Up {
            speed: Some(Speed::M10000)
        }
    );
    assert_eq!(ctrl.state(), State::Up);
    assert!(ctrl.link().up);
}

#[test]
fn x540_copper_phy_identified_and_advertised() {
    let (sim, mut ctrl) = world(ModelConfig::x540());
    bring_up(&sim, &mut ctrl);
    assert_eq!(ctrl.phy().kind, PhyType::Aq);
    assert_eq!(ctrl.phy().id, ixgbe::phy::id::X540);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert_eq!(
        ev,
        LinkEvent::Up {
            speed: Some(Speed::M10000)
        }
    );
    // 10G, 1G and 100M advertised.
    let adv = sim.with_device(|m, _| (m.phy_reg(7, 32), m.phy_reg(7, 0xC400), m.phy_reg(7, 16)));
    assert_eq!(adv.0 & 0x1000, 0x1000);
    assert_eq!(adv.1 & 0x8000, 0x8000);
    assert_eq!(adv.2 & 0x0100, 0x0100);
}

#[test]
fn x550_reads_its_nvm_through_firmware() {
    let (sim, mut ctrl) = world(ModelConfig::x550());
    bring_up(&sim, &mut ctrl);
    assert!(sim.with_device(|m, _| m.hostif_commands) > 0);
    let mut w = [0u16; 2];
    sim.run(ctrl.read_nvm(&sim, 0x2B, &mut w)).unwrap();
    assert_eq!(w[0], ixgbe_model::NVM_PHY_INIT_LIST);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    // NBASE-T speeds are left out of the default advertisement.
    let prov = sim.with_device(|m, _| m.phy_reg(7, 0xC400));
    assert_eq!(prov & 0x0C00, 0);
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
}

#[test]
fn kx4_backplane_links_through_autoc() {
    let (_sim, ctrl, _tx, _rx, _b) = live(ModelConfig::kx4());
    assert_eq!(ctrl.link().speed, Some(Speed::M10000));
}

#[test]
fn empty_cage_is_not_an_error_and_a_module_plugged_later_links() {
    let cfg = ModelConfig {
        sfp: None,
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg);
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.phy().sfp.is_none());
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    let (ev, _) = sim.run(ctrl.watchdog(&sim)).unwrap();
    assert_eq!(ev, LinkEvent::NoChange);
    sim.with_device(|m, _| m.set_sfp(Some(ixgbe_model::sfp_da_passive())));
    let ev = wait_link(&sim, &mut ctrl).unwrap();
    assert!(matches!(ev, LinkEvent::Up { .. }), "{ev:?}");
    assert_eq!(ctrl.phy().sfp.unwrap().kind, Some(SfpKind::DaCu));
    assert_eq!(
        sim.with_device(|m, _| m.take_corectl()),
        ixgbe_model::SEQ_DA_WORDS
    );
}

#[test]
fn third_party_optics_are_refused_unless_allowed() {
    let cfg = ModelConfig {
        sfp: Some(ixgbe_model::sfp_third_party_lr()),
        ..ModelConfig::default()
    };
    let (sim, mut ctrl) = world(cfg.clone());
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert!(
        matches!(e, Error::Unsupported(Unsupported::SfpModule { .. })),
        "{e:?}"
    );
    let mut c = config(&cfg);
    c.allow_unsupported_sfp = true;
    let (sim, mut ctrl) = world_with(cfg.clone(), c);
    sim.run(ctrl.reset(&sim)).unwrap();
    let any = ModelConfig {
        allow_any_sfp: true,
        ..cfg
    };
    let (sim, mut ctrl) = world(any);
    sim.run(ctrl.reset(&sim)).unwrap();
}

#[test]
fn bad_checksum_and_stuck_semaphores_are_reported() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MF::BadChecksum));
    let e = sim.run(ctrl.validate_nvm_checksum(&sim)).unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::NvmChecksum { .. })),
        "{e:?}"
    );

    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::SwsmStuck));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(e.kind(), Kind::Timeout, "{e:?}");

    let (sim, mut ctrl) = world(ModelConfig::x550());
    sim.with_device(|m, _| m.inject(MF::HostIfDisabled));
    // The reset clears HICR; firmware does not enable it again.
    sim.run(ctrl.reset(&sim)).unwrap();
    let e = sim.run(ctrl.validate_nvm_checksum(&sim)).unwrap_err();
    assert!(matches!(e, Error::Device(Fault::HostIfDisabled)), "{e:?}");
}

#[test]
fn vanished_device_is_gone() {
    let (sim, ctrl) = {
        let sim = sim::Sim::new(
            ixgbe_model::IxgbeModel::new(ModelConfig::default()),
            sim::DMA_BASE,
        );
        sim.with_device(|m, _| m.vanish());
        let r = ixgbe::Controller::new(sim.mmio(), config(&ModelConfig::default()));
        (sim, r)
    };
    let _ = sim;
    assert!(matches!(ctrl, Err(Error::Gone)));
}

/// `ixgbe_get_module_info()` over the model's module page: SFF-8079 for
/// a module without diagnostics, SFF-8472 with them, and the page bytes
/// readable through `read_sfp_byte`.
#[test]
fn module_info_reads_the_sff_8472_bytes() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let m = sim.run(ctrl.module_info(&sim)).unwrap();
    assert_eq!((m, m.eeprom_len()), (sff::Module::Sff8079, 256));
    let mut e = ixgbe_model::sfp_intel_sr();
    e[usize::from(sff::byte::SFF_8472_COMP)] = 0x01;
    e[usize::from(sff::byte::DIAG_MON_TYPE)] = sff::diag::DDM_IMPLEMENTED;
    sim.with_device(|m, _| m.set_sfp(Some(e)));
    let m = sim.run(ctrl.module_info(&sim)).unwrap();
    assert_eq!((m, m.eeprom_len()), (sff::Module::Sff8472, 512));
    let oui = [0x25u8, 0x26, 0x27].map(|o| sim.run(ctrl.read_sfp_byte(&sim, o)).unwrap());
    assert_eq!(oui, [0x00, 0x1B, 0x21]);
}
