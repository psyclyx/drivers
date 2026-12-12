//! Device-level faults through the model's `inject`, register faults
//! through `probe::Faulty`, and the errors and escalations they become.

mod common;

use common::*;
use hw::Window;
use probe::fault::{Faulty, Stuck};
use sof::wire::fsr::RomError;
use sof::{Controller, Error, Escalation, Fault, Invalid, IpcType, State, Unsupported, Wait};
use sof_model::{DSP_BAR, Fault as M, ModelConfig, SofModel, pci_config};

fn timeout_of(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

/// Probe, then boot with `fault` injected; the boot's result.
fn boot_with(cfg: &ModelConfig, fault: Option<M>) -> (S, Ctrl, sof::Result<()>) {
    let (sim, mut ctrl, pci) = world(cfg.clone());
    ctrl.init_pci(&pci);
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    if let Some(f) = fault {
        sim.with_device(|m, _| m.inject(f));
    }
    let f = file(cfg, 0x2000);
    let img = image(&ctrl, &f);
    let mut l = loader(&sim, ctrl.chip());
    let r = sim.run(ctrl.boot(&sim, &pci, &mut l, &img));
    (sim, ctrl, r)
}

#[test]
fn a_stuck_link_fails_the_probe() {
    let (sim, mut ctrl, pci) = world(ModelConfig::tgl());
    sim.with_device(|m, _| m.inject(M::LinkStuck));
    let e = sim.run(ctrl.probe(&sim, &pci)).unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::LinkReady));
    assert_eq!(ctrl.state(), State::Failed);
    // Boot refuses an unprobed controller.
    let f = file(&ModelConfig::tgl(), 0x2000);
    let img = image(&ctrl, &f);
    let mut l = loader(&sim, ctrl.chip());
    assert_eq!(
        sim.run(ctrl.boot(&sim, &pci, &mut l, &img)),
        Err(Invalid::NotProbed.into())
    );
}

#[test]
fn cores_that_never_power_fail_the_boot() {
    for (cfg, wait) in [
        (ModelConfig::tgl(), Wait::CorePowerUp(1)),
        (ModelConfig::mtl(), Wait::Subsystem),
    ] {
        let (_sim, ctrl, r) = boot_with(&cfg, Some(M::CoresNeverPower));
        let e = r.unwrap_err();
        assert_eq!(timeout_of(&e), Some(wait));
        assert_eq!(ctrl.escalation(&e), Escalation::Disable);
        assert_eq!(ctrl.state(), State::Failed);
    }
}

#[test]
fn a_silent_rom_is_tried_three_times() {
    let (sim, ctrl, r) = boot_with(&ModelConfig::cnl(), Some(M::RomNoAck));
    assert_eq!(timeout_of(&r.unwrap_err()), Some(Wait::RomAck));
    assert_eq!(ctrl.detected().boot_attempts, 3);
    // Each failed attempt powered the cores back down.
    assert_eq!(sim.with_device(|m, _| m.adspcs()) >> 24, 0);
    // And the DSP was disabled (PPCTL.GPROCEN cleared).
    assert_eq!(
        sim.with_device(|m, _| m.ppctl()) & sof::regs::Ppctl::GPROCEN.mask(),
        0
    );
}

#[test]
fn a_rom_that_needs_retries_still_boots() {
    for cfg in [ModelConfig::tgl(), ModelConfig::lnl()] {
        let (_sim, ctrl, r) = boot_with(&cfg, Some(M::RomInitFails(2)));
        r.unwrap();
        assert_eq!(ctrl.detected().boot_attempts, 3);
        assert_eq!(ctrl.state(), State::Running);
    }
}

#[test]
fn a_bad_image_is_refused_by_the_rom() {
    let cfg = ModelConfig::tgl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    ctrl.init_pci(&pci);
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    // A payload without the image magic.
    let f = sof_model::firmware_file(&cfg, &vec![0x11u8; 0x2000]);
    let img = image(&ctrl, &f);
    let mut l = loader(&sim, ctrl.chip());
    let e = sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::FwEntered));
    let st = ctrl.rom_status();
    assert_eq!(st.error, RomError(44));
    assert!(
        format!("{st}").contains("signature verification failed"),
        "{st}"
    );
    // The stream was cleaned up: BDL pointer and control cleared.
    let t = sim.trace();
    let sd = sof::regs::sd_base(7);
    assert_eq!(wr(&t, sd + 0x18).last(), Some(&0));
    assert_eq!(wr(&t, sd).last(), Some(&0));
}

#[test]
fn no_fw_entered_and_no_fw_ready() {
    let (_s, _c, r) = boot_with(&ModelConfig::mtl(), Some(M::NoFwEntered));
    assert_eq!(timeout_of(&r.unwrap_err()), Some(Wait::FwEntered));
    let (_s, ctrl, r) = boot_with(&ModelConfig::tgl(), Some(M::NoFwReady));
    let e = r.unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::FwReady));
    assert_eq!(ctrl.escalation(&e), Escalation::Disable);
}

#[test]
fn an_incompatible_abi_is_refused_at_fw_ready() {
    let (_s, ctrl, r) = boot_with(&ModelConfig::tgl(), Some(M::BadAbi));
    let e = r.unwrap_err();
    assert!(
        matches!(e, Error::Device(Fault::Abi(a)) if a.major() == 4),
        "{e:?}"
    );
    assert_eq!(ctrl.state(), State::Failed);
}

#[test]
fn d0i3_that_never_completes_times_out_and_reverts() {
    let (sim, mut ctrl, pci) = world(ModelConfig::tgl());
    bring_up(&sim, &mut ctrl, &pci);
    sim.with_device(|m, _| m.inject(M::D0i3Stuck));
    let e = sim.run(ctrl.set_d0i3(&sim, true)).unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::D0i3));
    assert_eq!(ctrl.escalation(&e), Escalation::None);
    assert!(!ctrl.detected().d0i3);
    assert_eq!(ctrl.state(), State::Running);
}

#[test]
fn configuration_mismatches_are_refused() {
    // MTL does not speak IPC3.
    let cfg = ModelConfig::mtl();
    let config = config_for(&cfg).with_ipc(IpcType::Ipc3);
    let (sim, mut ctrl, pci) = world_with(cfg, &config);
    assert_eq!(
        sim.run(ctrl.probe(&sim, &pci)),
        Err(Unsupported::Ipc.into())
    );
    // An IPC3 image for an IPC4 controller.
    let (sim, mut ctrl, pci) = world(ModelConfig::lnl());
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    let f = file(&ModelConfig::tgl(), 0x2000);
    let img = sof::Image::parse(&f, sof::ImageKind::Ipc3, 0).unwrap();
    let mut l = loader(&sim, ctrl.chip());
    assert_eq!(
        sim.run(ctrl.boot(&sim, &pci, &mut l, &img)),
        Err(Invalid::ImageKind.into())
    );
    // ICL without the ICCMAX buffers.
    let cfg = ModelConfig::icl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    let mut l = sof::CodeLoader::new(sim.alloc(4096, 128), sim.alloc(0x1_0000, 4096)).unwrap();
    assert!(matches!(
        sim.run(ctrl.boot(&sim, &pci, &mut l, &img)),
        Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    // A payload larger than the loader's buffer.
    let cfg = ModelConfig::cnl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    let f = file(&cfg, 0x2_0000);
    let img = image(&ctrl, &f);
    let mut l = loader(&sim, ctrl.chip());
    assert!(matches!(
        sim.run(ctrl.boot(&sim, &pci, &mut l, &img)),
        Err(Error::Invalid(Invalid::BufferTooSmall { .. }))
    ));
    // Nothing to do before boot.
    assert_eq!(
        ctrl.submit(sof::Request::Ipc3(&[0; 12]), 0),
        Err(Invalid::NotRunning.into())
    );
}

#[test]
fn a_dsp_function_without_the_processing_pipe_is_not_ours() {
    // A capability list that ends at once: LLCH stuck at zero.
    let cfg = ModelConfig::tgl();
    let pci = pci_config(&cfg);
    let sim = sim::Sim::new(SofModel::new(cfg.clone()), sim::DMA_BASE);
    let stuck = Stuck {
        offset: sof::regs::SOF_HDA_LLCH.offset,
        mask: u64::MAX,
        value: 0,
    };
    let hda = Faulty::new(Window::new(sim.mmio(), 0), stuck);
    let dsp = Faulty::new(Window::new(sim.mmio(), DSP_BAR), stuck);
    let mut ctrl = Controller::new(hda, dsp, config_for(&cfg));
    assert_eq!(
        sim.run(ctrl.probe(&sim, &pci)),
        Err(Unsupported::NoDsp.into())
    );
}

#[test]
fn a_departed_device_is_gone() {
    let (sim, mut ctrl, pci) = world(ModelConfig::tgl_ipc4());
    bring_up(&sim, &mut ctrl, &pci);
    sim.with_device(|m, _| m.vanish());
    let req = sof::Request::Ipc4 {
        header: sof::wire::ipc4::Header::set_d0ix(0),
        payload: &[],
    };
    let e = sim
        .run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .unwrap_err();
    assert_eq!(e, Error::Gone);
    assert_eq!(ctrl.escalation(&e), Escalation::None);
    let irq = ctrl.irq_handle().take_irq();
    assert!(irq.is_gone());
    assert!(!ctrl.on_irq(irq));
}
