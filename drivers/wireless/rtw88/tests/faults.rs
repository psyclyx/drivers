//! Faults the device or its firmware expresses, each ending in the error
//! Linux would report, labelled with the wait that saw it.

mod common;

use common::*;
use rtw88::ctrl::State;
use rtw88::regs::{self, bits::BIT_MCUFWDL_EN, ocp};
use rtw88::wire::fw::FwError;
use rtw88::{Error, Fault, Invalid, Wait};
use rtw88_model::{Fault as F, ModelConfig, firmware_for};

/// Bring up with `fault` injected; the error.
fn up_with(cfg: ModelConfig, fault: F) -> (S, Ctrl, Error) {
    let (sim, mut ctrl, _pci, mut r) = world(cfg);
    sim.with_device(|m, _| m.inject(fault));
    let plans = r.plans();
    let fw = firmware_for(ctrl.chip());
    let Rings { rsvd, h2cq, .. } = &mut r;
    let e = sim
        .run(ctrl.bring_up(&sim, &plans, rsvd, h2cq, &fw))
        .unwrap_err();
    (sim, ctrl, e)
}

fn timed_out(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

#[test]
fn no_power() {
    let (sim, ctrl, e) = up_with(ModelConfig::rtl8822b(), F::NoPower);
    assert_eq!(timed_out(&e), Some(Wait::PowerPoll(0x0005)));
    assert_eq!(ctrl.state(), State::Failed);
    // linux: rtw_pwr_cmd_polling() toggled PFM_WOWL before its second poll.
    let t = sim.trace();
    assert!(
        writes(&t, regs::SYS_PW_CTRL.offset)
            .into_iter()
            .any(|(_, v)| v & (1 << 3) != 0)
    );
}

#[test]
fn download_faults() {
    let (sim, ctrl, e) = up_with(ModelConfig::rtl8822b(), F::BcnStuck);
    assert_eq!(timed_out(&e), Some(Wait::BcnValid));
    assert_eq!(ctrl.state(), State::Failed);
    // linux: dlfw_fail: MCUFWDL_EN off, CPU on; then err_off powers down.
    sim.with_device(|m, _| {
        assert_eq!(m.reg(regs::MCUFW_CTRL.offset) & BIT_MCUFWDL_EN, 0);
        assert!(!m.powered());
    });
    let (_, _, e) = up_with(ModelConfig::rtl8822c(), F::DdmaStuck);
    assert_eq!(timed_out(&e), Some(Wait::Ddma));
    let (_, _, e) = up_with(ModelConfig::rtl8822b(), F::FwChecksum);
    assert_eq!(e, Error::Device(Fault::FwChecksum(ocp::DMEM)));
    let (_, _, e) = up_with(ModelConfig::rtl8821c(), F::FwHang);
    assert_eq!(timed_out(&e), Some(Wait::FwReady));
    let (_, _, e) = up_with(ModelConfig::rtl8822b(), F::FwBadKey);
    assert_eq!(e, Error::Device(Fault::FwKey));
    assert!(e.to_string().contains("key"));
}

#[test]
fn legacy_download_faults() {
    let (_, _, e) = up_with(ModelConfig::rtl8723d(), F::LegacyNoReport);
    assert_eq!(timed_out(&e), Some(Wait::FwdlReport));
    let (_, _, e) = up_with(ModelConfig::rtl8723d(), F::FwHang);
    assert_eq!(timed_out(&e), Some(Wait::FwReadyLegacy));
}

#[test]
fn mac_init_faults() {
    let (_, ctrl, e) = up_with(ModelConfig::rtl8822b(), F::LltStuck);
    assert_eq!(timed_out(&e), Some(Wait::Llt));
    assert_eq!(ctrl.state(), State::Failed);
    let (_, _, e) = up_with(ModelConfig::rtl8723d(), F::LltStuck);
    assert_eq!(timed_out(&e), Some(Wait::Llt));
    let (_, _, e) = up_with(ModelConfig::rtl8822b(), F::H2cQueueMismatch);
    assert!(matches!(e, Error::Device(Fault::H2cQueue { free, size: 1024 }) if free != 1024));
}

#[test]
fn efuse_stuck() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    sim.with_device(|m, _| m.inject(F::EfuseStuck));
    let plans = r.plans();
    let fw = firmware_for(ctrl.chip());
    let mut phy = vec![0u8; 1024];
    let mut log = vec![0u8; 1024];
    let e = sim
        .run(ctrl.probe(&sim, &plans, &mut r.rsvd, &fw, &mut phy, &mut log))
        .unwrap_err();
    assert_eq!(timed_out(&e), Some(Wait::Efuse));
    // linux: rtw_chip_efuse_disable() runs on the way out.
    sim.with_device(|m, _| assert!(!m.powered()));
    // Buffers smaller than the chip's e-fuse are refused before anything is touched.
    let e = sim
        .run(ctrl.probe(&sim, &plans, &mut r.rsvd, &fw, &mut phy[..10], &mut log))
        .unwrap_err();
    assert!(matches!(e, Error::Device(Fault::Efuse(_))));
}

#[test]
fn a_bad_file_is_refused_before_the_download() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    sim.run(ctrl.power_on(&sim)).unwrap();
    let mut fw = firmware_for(ctrl.chip());
    fw.pop();
    let e = sim
        .run(ctrl.download_firmware(&sim, &mut r.rsvd, &fw))
        .unwrap_err();
    assert!(matches!(
        e,
        Error::Invalid(Invalid::Firmware(FwError::SizeMismatch { .. }))
    ));
    assert_eq!(ctrl.state(), State::PoweredOn, "nothing was written");
    let e = sim
        .run(ctrl.download_firmware(&sim, &mut r.rsvd, &[0; 10]))
        .unwrap_err();
    assert_eq!(e, Error::Invalid(Invalid::Firmware(FwError::Truncated)));
}

#[test]
fn the_device_vanishes() {
    let (sim, mut ctrl, _pci, mut r) = world(ModelConfig::rtl8822b());
    sim.run(ctrl.power_on(&sim)).unwrap();
    sim.with_device(|m, _| m.vanish());
    let fw = firmware_for(ctrl.chip());
    let e = sim
        .run(ctrl.download_firmware(&sim, &mut r.rsvd, &fw))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    // Attach to a vanished device.
    let e = rtw88::Controller::new(sim.mmio(), *ctrl.config()).err();
    assert_eq!(e, Some(Error::Gone));
    // Every data-path read notices too.
    assert_eq!(r.beq.reclaim(), Err(Error::Gone));
    assert_eq!(r.rxq.poll(&sim, 8), Err(Error::Gone));
    assert!(ctrl.irq_handle().take_irq().gone);
}
