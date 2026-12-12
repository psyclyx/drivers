//! Double VLAN mode after the package download (`ice_set_vlan_mode()`,
//! `ice_post_pkg_dwnld_vlan_mode_cfg()`): the probe, the DVM sequence, the
//! SVM fallback, and what the mode changes downstream (VSI context, Rx
//! context, Tx tag placement).

mod common;

use common::*;
use ice::error::{Error, Fault};
use ice::regs;
use ice::tx::TxFlags;
use ice::wire::aq::opc;
use ice::wire::ctx::RxqCtx;
use ice::wire::desc::TxCmd;
use ice::wire::vlan::{self, VlanModeParams};
use ice::wire::vsi;
use ice_model::{Fault as MFault, ModelConfig, pkg};
use libie::AqRc;
use libie::cq::Data;

fn rx_l2tsel(sim: &S, q: usize) -> u8 {
    let mut d = [0u32; 8];
    for (i, w) in d.iter_mut().enumerate() {
        *w = reg(sim, regs::qrx_context(i, q).offset);
    }
    RxqCtx::from_dwords(&d).l2tsel
}

#[test]
fn a_dvm_package_on_dvm_firmware_runs_double_vlan() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let v = ctrl.detected().vlan;
    assert!(v.dvm);
    assert_eq!(
        (v.pkg_supports, v.fw_supports, v.fell_back),
        (Some(true), Some(true), false)
    );
    // one DVM label, one SVM label
    assert_eq!(v.boost_updates, 2);
    sim.with_device(|m, _| {
        assert!(m.vlan_dvm());
        assert_eq!(m.port_dvm(), Some(true));
        // ice_dvm_dflt_recipes[]
        let r = m.recipe(vlan::SW_LKUP_VLAN).unwrap();
        assert_eq!(vlan::recipe_lookup(r, 1), (0x0B | 0x80, 0));
        assert_eq!(vlan::recipe_lookup(r, 2), (1, vlan::PKT_VLAN_MASK));
        let r = m.recipe(vlan::SW_LKUP_PROMISC_VLAN).unwrap();
        assert_eq!(vlan::recipe_lookup(r, 2), (0x0B | 0x80, 0));
        // the DVM entry all don't-care, the SVM one with a never-match bit
        let b = m.boost_updates();
        assert_eq!(b.get(&pkg::BOOST_DVM), Some(&[0xFF, 0xFF]));
        assert_eq!(b.get(&pkg::BOOST_SVM), Some(&[0xF7, 0xF7]));
        assert!(!b.contains_key(&pkg::BOOST_OTHER));
    });
    // the VSI leaves both tags in the packet and accepts the outer on Tx
    let num = ctrl.vsi().unwrap().num;
    let p = sim.with_device(|m, _| m.vsi_props(num)).unwrap();
    assert_eq!(
        p.outer_vlan_flags,
        vsi::OUTER_VLAN_TX_MODE_ALL | vsi::OUTER_TAG_VLAN_8100 | vsi::OUTER_VLAN_EMODE_NOTHING
    );
    assert_ne!(p.inner_vlan_flags & vsi::INNER_VLAN_EMODE_NOTHING, 0);
    let (_tx, _rx, _b) = queue_pair(&sim, &mut ctrl, 0);
    assert_eq!(rx_l2tsel(&sim, 0), 0);
}

#[test]
fn a_package_without_dvm_stays_single() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.run(ctrl.load_package(&sim, &pkg::svm_package()))
        .expect("package");
    let v = ctrl.detected().vlan;
    assert_eq!(
        (v.dvm, v.pkg_supports, v.fw_supports),
        (false, Some(false), None)
    );
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert!(!cmds.contains(&opc::SET_VLAN_MODE));
    assert!(!cmds.contains(&opc::SET_PORT_PARAMS));
    sim.run(ctrl.add_vsi(&sim, 0, 1)).unwrap();
    let (mut tx, _rx, _b) = queue_pair(&sim, &mut ctrl, 0);
    assert_eq!(rx_l2tsel(&sim, 0), 1);
    assert!(!tx.vlan_l2tag2());
    let f = test_frame(80);
    let _ = transmit(
        &sim,
        &mut tx,
        &f,
        TxFlags {
            vlan: Some(7),
            ..TxFlags::default()
        },
    );
    let out = sim.with_device(|m, _| m.take_transmitted()).unwrap();
    assert!(out.cmd.is_set(TxCmd::IL2TAG1));
    assert_eq!(out.outer_vlan, None);
    assert_eq!(out.bytes[12..16], [0x81, 0x00, 0x00, 0x07]);
}

#[test]
fn firmware_without_vlan_modes_stays_single() {
    let (sim, mut ctrl) = world(ModelConfig {
        fw_dvm: false,
        ..ModelConfig::default()
    });
    bring_up(&sim, &mut ctrl);
    let v = ctrl.detected().vlan;
    assert_eq!(
        (v.dvm, v.pkg_supports, v.fw_supports),
        (false, Some(true), Some(false))
    );
    assert!(!sim.with_device(|m, _| m.commands().contains(&opc::SET_VLAN_MODE)));
}

#[test]
fn a_failed_dvm_setup_falls_back_to_svm() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::ADD_RECIPE,
            rc: AqRc::Eio,
        });
    });
    sim.run(ctrl.load_package(&sim, &pkg::default_package()))
        .expect("SVM is a success");
    let v = ctrl.detected().vlan;
    assert!(v.fell_back && !v.dvm);
    sim.with_device(|m, _| {
        assert!(!m.vlan_dvm());
        assert_eq!(m.port_dvm(), Some(false));
        let sets = m
            .commands()
            .iter()
            .filter(|c| **c == opc::SET_VLAN_MODE)
            .count();
        assert_eq!(sets, 2, "DVM, then SVM");
    });
}

#[test]
fn a_failed_svm_fallback_fails_the_package() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| {
        m.inject(MFault::Command {
            opcode: opc::SET_PORT_PARAMS,
            rc: AqRc::Eio,
        });
    });
    let e = sim
        .run(ctrl.load_package(&sim, &pkg::default_package()))
        .unwrap_err();
    assert!(
        matches!(
            e,
            Error::Device(Fault::Command {
                opcode: opc::SET_PORT_PARAMS,
                ..
            })
        ),
        "{e:?}"
    );
    // the lock was released all the same
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert_eq!(cmds.last(), Some(&libie::opc::RELEASE_RES));
}

#[test]
fn the_mode_is_set_only_after_a_download_under_the_lock() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    let p = VlanModeParams::SVM.encode();
    let e = sim
        .run(ctrl.command(&sim, vlan::set_vlan_mode(), Data::Write(&p)))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Device(Fault::Command {
            rc: AqRc::Eperm,
            ..
        })
    ));
    // a second load finds the package in place: no mode change, the mode read
    let again = sim
        .run(ctrl.load_package(&sim, &pkg::default_package()))
        .unwrap();
    assert_eq!(again.buffers, 0);
    assert!(ctrl.detected().vlan.dvm);
}

#[test]
fn a_package_another_function_loaded_is_read_not_configured() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.run(ctrl.reset(&sim)).unwrap();
    sim.run(ctrl.discover(&sim)).unwrap();
    sim.with_device(|m, _| m.inject(MFault::PkgPreloaded));
    sim.run(ctrl.load_package(&sim, &pkg::default_package()))
        .expect("already loaded");
    let v = ctrl.detected().vlan;
    assert_eq!((v.dvm, v.pkg_supports), (false, None));
    let cmds = sim.with_device(|m, _| m.commands().to_vec());
    assert!(!cmds.contains(&opc::UPLOAD_SECTION));
    assert_eq!(cmds.iter().filter(|c| **c == opc::GET_VLAN_MODE).count(), 1);
}

#[test]
fn a_global_reset_forgets_the_mode() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    bring_up(&sim, &mut ctrl);
    sim.run(ctrl.global_reset(&sim, false)).unwrap();
    assert!(!sim.with_device(|m, _| m.vlan_dvm()));
    bring_up(&sim, &mut ctrl);
    assert!(ctrl.detected().vlan.dvm);
    assert!(sim.with_device(|m, _| m.vlan_dvm()));
}
