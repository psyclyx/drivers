//! Device faults the model injects, and what the driver makes of them.

mod common;

use common::*;
use hw::error::Kind;
use ixgbe::ctrl::{LinkEvent, State};
use ixgbe::regs::{CTRL, Ctrl};
use ixgbe::{Error, Wait};
use ixgbe_model::{Fault as MF, ModelConfig};

fn timeout_on(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

#[test]
fn stuck_eerd_mdio_and_host_interface_time_out_with_their_labels() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MF::EerdNeverDone));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(timeout_on(&e), Some(Wait::EerdDone), "{e:?}");
    assert_eq!(ctrl.state(), State::Failed);

    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::MdiNeverDone));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(timeout_on(&e), Some(Wait::MdiCommand), "{e:?}");

    let (sim, mut ctrl) = world(ModelConfig::x550());
    sim.with_device(|m, _| m.inject(MF::HostIfStuck));
    // The device capabilities read at reset is one Linux ignores.
    sim.run(ctrl.reset(&sim)).unwrap();
    let e = sim.run(ctrl.validate_nvm_checksum(&sim)).unwrap_err();
    assert_eq!(timeout_on(&e), Some(Wait::HostIf), "{e:?}");
}

#[test]
fn firmware_holding_the_resource_times_out_on_82599_and_is_overridden_on_x540() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MF::FirmwareHoldsSwFw));
    // The 82599 needs MAC_CSR_SM for the SFP init sequence.
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(timeout_on(&e), Some(Wait::SwFwSync), "{e:?}");

    // linux ixgbe_acquire_swfw_sync_X540(): "the SW can assume that the
    // FW/HW malfunctions" and takes the resource after the bound.
    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::FirmwareHoldsSwFw));
    sim.run(ctrl.reset(&sim)).expect("forced acquisition");
}

#[test]
fn reset_that_never_clears_is_reported_after_the_full_sequence() {
    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::ResetStuck));
    let e = sim.run(ctrl.reset(&sim)).unwrap_err();
    assert_eq!(timeout_on(&e), Some(Wait::ResetDone), "{e:?}");
    assert!(ctrl.detected().reset_incomplete);
}

#[test]
fn stuck_primary_disable_asks_for_a_double_reset() {
    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::GioStuck));
    sim.clear_trace();
    sim.run(ctrl.reset(&sim)).unwrap();
    let resets = writes(&sim.trace(), CTRL.offset)
        .into_iter()
        .filter(|(_, v)| v & u64::from(Ctrl::RST_MASK) != 0)
        .count();
    assert_eq!(resets, 2, "IXGBE_FLAGS_DOUBLE_RESET_REQUIRED");
    assert!(!ctrl.detected().double_reset, "cleared by the second reset");
}

#[test]
fn a_silent_module_is_an_empty_cage() {
    let (sim, mut ctrl) = world(ModelConfig::default());
    sim.with_device(|m, _| m.inject(MF::SfpNoAck));
    sim.run(ctrl.reset(&sim)).expect("-ENOENT is not an error");
    assert!(ctrl.phy().sfp.is_none());
}

#[test]
fn a_link_that_never_comes_up_rearms_lsc_after_try_link() {
    let (sim, mut ctrl) = world(ModelConfig::x540());
    sim.with_device(|m, _| m.inject(MF::LinkNeverUp));
    bring_up(&sim, &mut ctrl);
    let (mut tx, mut rx) = rings(&sim, &ctrl, RING);
    let bufs = rx_buffers(&sim, 8);
    configure(&sim, &mut ctrl, &mut tx, &mut rx, &bufs);
    assert!(!ctrl.lsc_armed());
    assert_eq!(wait_link(&sim, &mut ctrl).unwrap(), LinkEvent::NoChange);
    assert!(ctrl.lsc_armed(), "IXGBE_TRY_LINK_TIMEOUT passed");
    // The partner arrives: LSC, the watchdog reports it.
    sim.with_device(|m, _| {
        m.clear_faults();
        m.set_partner(true);
    });
    assert!(matches!(
        wait_link(&sim, &mut ctrl).unwrap(),
        LinkEvent::Up { .. }
    ));
}

#[test]
fn gone_mid_operation_is_gone() {
    let (sim, mut ctrl, mut tx, _rx, _bufs) = live(ModelConfig::default());
    sim.with_device(|m, _| m.vanish());
    assert_eq!(ctrl.update_stats().unwrap_err().kind(), Kind::Gone);
    assert_eq!(sim.run(ctrl.watchdog(&sim)).unwrap_err().kind(), Kind::Gone);
    assert_eq!(sim.run(ctrl.reset(&sim)).unwrap_err().kind(), Kind::Gone);
    // The data path cannot fail: the frame just never completes.
    let (_b, h) = transmit(&sim, &mut tx, &test_frame(60));
    assert!(!tx.reclaim(&sim, &h));
}
