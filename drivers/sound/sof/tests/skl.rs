//! Skylake and Kabylake: no ROM purge request, core 0 enabled by hand, and
//! the image fed through the code-loader DMA in BAR 4 a buffer at a time
//! (`hda-loader-skl.c`), against the model's Skylake ROM.

mod common;

use common::*;
use hw::Mmio;
use sim::trace;
use sof::regs::{self, SdCtl};
use sof::wire::fsr::RomError;
use sof::wire::ipc4::Header;
use sof::{CodeLoader, Error, Fault, Request, State, Unsupported, Wait};
use sof_model::{DSP_BAR, Fault as M, ModelConfig};

fn timeout_of(e: &Error) -> Option<Wait> {
    match e {
        Error::Timeout { waiting_for, .. } => Some(*waiting_for),
        _ => None,
    }
}

/// A loader whose image buffer is `buf` bytes: the code-loader DMA
/// buffer is that much (Linux's is 128 KiB).
fn small_loader(sim: &S, buf: usize) -> CodeLoader<Dma> {
    CodeLoader::new(sim.alloc(4096, 128), sim.alloc(buf, 4096)).unwrap()
}

/// Probe, inject `fault`, boot `payload_len` bytes through a `buf`-byte
/// buffer.
fn boot(
    cfg: &ModelConfig,
    fault: Option<M>,
    payload_len: usize,
    buf: usize,
) -> (S, Ctrl, sof::Result<()>, Vec<u8>) {
    let (sim, mut ctrl, pci) = world(cfg.clone());
    ctrl.init_pci(&pci);
    sim.run(ctrl.probe(&sim, &pci)).unwrap();
    if let Some(f) = fault {
        sim.with_device(|m, _| m.inject(f));
    }
    let f = file(cfg, payload_len);
    let img = image(&ctrl, &f);
    let payload = img.payload.to_vec();
    let mut l = small_loader(&sim, buf);
    let r = sim.run(ctrl.boot(&sim, &pci, &mut l, &img));
    (sim, ctrl, r, payload)
}

#[test]
fn skl_boots_over_the_code_loader_dma() {
    let cfg = ModelConfig::skl();
    let (sim, mut ctrl, r, payload) = boot(&cfg, None, 0x2000, 0x1_0000);
    r.unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.downloaded().to_vec()), payload);
    let d = ctrl.detected();
    assert_eq!(d.boot_attempts, 1);
    assert_eq!(d.cores, 1);
    assert!(!d.imr_supported, "Skylake never boots from IMR");
    assert!(!d.l1_disabled, "no host stream was used");
    assert_eq!(d.fw.config.and_then(|c| c.max_libs), Some(4));
    // The Skylake windows: the uplink at 0x9000, the host box at 0xa000.
    assert_eq!(ctrl.channel().dsp_box.offset, 0x9000);
    assert_eq!(ctrl.channel().host_box.offset, 0xa000);
    assert_eq!(
        ctrl.rom_status().fsr.state(),
        sof::wire::fsr::STATE_FW_ENTERED
    );

    let t = sim.trace();
    // No purge request: the host doorbell's first write is FW_CONFIG.
    let req = wr(&t, DSP_BAR + regs::HDA_DSP_REG_HIPCI.offset);
    assert_eq!(
        req[0],
        u64::from(Header::fw_config(256).primary | sof::quirks::IPC_BUSY)
    );
    // The stream: one BDL entry, CBL = the buffer, LVI 0, stream 1, RUN.
    let base = DSP_BAR + regs::CL_SD_BASE;
    assert_eq!(wr(&t, base + 0x08).last(), Some(&0), "CBL cleared after");
    assert!(wr(&t, base + 0x08).contains(&0x1_0000));
    assert!(wr(&t, base).iter().any(|v| (v >> 20) & 0xf == 1));
    assert!(
        wr(&t, base)
            .iter()
            .any(|v| v & u64::from(SdCtl::RUN.mask()) != 0)
    );
    // One last fill: SPIB = the payload, then cleanup's zero.
    let spib = wr(&t, DSP_BAR + regs::SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB.offset);
    assert_eq!(spib, [payload.len() as u64, 0]);
    // The last fill never enables the CL_DMA interrupt.
    let adspic = wr(&t, DSP_BAR + regs::HDA_DSP_REG_ADSPIC.offset);
    assert!(adspic.iter().all(|v| v & 2 == 0));
    // Stopped and cleaned up.
    let ctl = ctrl.dsp().read(regs::HDA_CL_SD_CTL).0;
    assert_eq!(ctl & 0x00ff_ffff, 0);
    // The firmware answers on the Skylake windows.
    let mut reply = [0u8; 64];
    let req = Request::Ipc4 {
        header: Header::fw_config(64),
        payload: &[],
    };
    let n = sim
        .run(ctrl.ipc(&sim, req, &mut reply, &mut sof::ignore_inbound))
        .expect("FW_CONFIG exchange");
    assert!(n > 0);
}

#[test]
fn kbl_feeds_a_small_buffer_several_times() {
    let cfg = ModelConfig::kbl();
    // 0x1000-byte buffer: several full fills, each waited for, then the rest.
    let (sim, ctrl, r, payload) = boot(&cfg, None, 0x2c00, 0x1000);
    r.unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.downloaded().to_vec()), payload);
    let t = sim.trace();
    let spib = wr(&t, DSP_BAR + regs::SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB.offset);
    let n = payload.len();
    let full = n.div_ceil(0x1000) - 1;
    let mut want = vec![0x1000u64; full];
    want.push((n - full * 0x1000) as u64);
    want.push(0);
    assert_eq!(spib, want);
    // CL_DMA interrupt on for every full fill, off for the last.
    let adspic = wr(&t, DSP_BAR + regs::HDA_DSP_REG_ADSPIC.offset);
    assert_eq!(adspic.iter().filter(|v| *v & 2 != 0).count(), 1);
    assert_eq!(adspic.last().map(|v| v & 2), Some(0));
    // Every full fill was acknowledged (SD_STS write one to clear).
    let acks = trace::writes(&t, DSP_BAR + regs::HDA_CL_SD_STS.offset)
        .into_iter()
        .filter(|(_, v)| *v == u64::from(regs::SD_INT_COMPLETE))
        .count();
    assert_eq!(acks, full);
    // Each fill was fenced before it was handed over.
    assert!(trace::fences(&t).count() > full);
}

#[test]
fn a_payload_of_whole_buffers_ends_with_a_full_last_fill() {
    // The model pads an IPC4 payload to 256 bytes: a 256-byte buffer
    // divides it, so the last fill is a full one, sent without waiting.
    let (sim, ctrl, r, payload) = boot(&ModelConfig::skl(), None, 0x1000, 256);
    r.unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.downloaded().to_vec()), payload);
    let n = payload.len();
    assert_eq!(n % 256, 0);
    let t = sim.trace();
    let spib = wr(&t, DSP_BAR + regs::SOF_HDA_ADSP_REG_CL_SPBFIFO_SPIB.offset);
    assert_eq!(spib.len(), n / 256 + 1);
    assert!(spib[..n / 256].iter().all(|v| *v == 256));
    let waited = trace::writes(&t, DSP_BAR + regs::HDA_CL_SD_STS.offset)
        .into_iter()
        .filter(|(_, v)| *v == u64::from(regs::SD_INT_COMPLETE))
        .count();
    assert_eq!(waited, n / 256 - 1, "the last full fill is not waited for");
}

#[test]
fn a_rom_that_needs_a_second_try_still_boots() {
    let (_, ctrl, r, _) = boot(
        &ModelConfig::skl(),
        Some(M::RomInitFails(1)),
        0x2000,
        0x1_0000,
    );
    r.unwrap();
    assert_eq!(ctrl.detected().boot_attempts, 2);
}

#[test]
fn a_rom_that_never_initialises_is_tried_twice() {
    let (sim, ctrl, r, _) = boot(&ModelConfig::skl(), Some(M::RomNoAck), 0x2000, 0x1_0000);
    let e = r.unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::RomInit));
    assert_eq!(ctrl.detected().boot_attempts, 2);
    assert_eq!(ctrl.state(), State::Failed);
    // The core went down again after each attempt.
    assert_eq!(sim.with_device(|m, _| m.adspcs()) >> 24, 0);
}

#[test]
fn a_stuck_dma_times_out_and_powers_the_core_down() {
    let (sim, ctrl, r, _) = boot(&ModelConfig::skl(), Some(M::ClDmaStuck), 0x2000, 0x1000);
    let e = r.unwrap_err();
    assert_eq!(timeout_of(&e), Some(Wait::ClDma));
    assert_eq!(sim.with_device(|m, _| m.adspcs()) >> 24, 0);
    let ctl = ctrl.dsp().read(regs::HDA_CL_SD_CTL).0;
    assert_eq!(ctl & SdCtl::RUN.mask(), 0, "stream stopped");
}

#[test]
fn a_dma_error_is_the_copy_failing() {
    let (_, _ctrl, r, _) = boot(&ModelConfig::skl(), Some(M::ClDmaFifoError), 0x2000, 0x1000);
    assert!(matches!(r, Err(Error::Device(Fault::ClDma { sts })) if sts & 0x08 != 0));
}

#[test]
fn no_fw_entered_and_a_refused_image() {
    let (_, _ctrl, r, _) = boot(&ModelConfig::skl(), Some(M::NoFwEntered), 0x2000, 0x1_0000);
    assert_eq!(timeout_of(&r.unwrap_err()), Some(Wait::FwEntered));
    // A payload without the magic: the ROM reports 44 and never enters.
    let cfg = ModelConfig {
        image_magic: b"NOPE".to_vec(),
        ..ModelConfig::skl()
    };
    let (_, ctrl, r, _) = boot(&cfg, None, 0x2000, 0x1_0000);
    assert_eq!(timeout_of(&r.unwrap_err()), Some(Wait::FwEntered));
    assert_eq!(ctrl.rom_status().error, RomError(44));
}

#[test]
fn skylake_has_no_d0i3_imr_boot_or_libraries() {
    let cfg = ModelConfig::skl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    let mut l = bring_up(&sim, &mut ctrl, &pci);
    assert_eq!(
        sim.run(ctrl.set_d0i3(&sim, true)),
        Err(Unsupported::D0i3.into())
    );
    let lib = sof_model::library_file(&cfg, 0x1000);
    let lib = sof::Ipc4Image::parse(&lib, ctrl.chip().man4_fw_hdr_offset, 1).unwrap();
    assert_eq!(
        sim.run(ctrl.load_library(&sim, &mut l, &lib)),
        Err(Unsupported::Library.into())
    );
    sim.run(ctrl.power_down(&sim)).unwrap();
    assert_eq!(
        sim.run(ctrl.boot_imr(&sim, &pci)),
        Err(Unsupported::ImrBoot.into())
    );
    // A full boot again works (the ROM re-arms with the core).
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    assert_eq!(sim.with_device(|m, _| m.boots()), 2);
}

#[test]
fn a_crashed_skylake_reboots() {
    let cfg = ModelConfig::skl();
    let (sim, mut ctrl, pci) = world(cfg.clone());
    let mut l = bring_up(&sim, &mut ctrl, &pci);
    sim.with_device(|m, _| m.panic(sof::wire::ipc3::PanicCode::Assert));
    let req = Request::Ipc4 {
        header: Header::fw_config(16),
        payload: &[],
    };
    let e = sim
        .run(ctrl.ipc(&sim, req, &mut [], &mut sof::ignore_inbound))
        .unwrap_err();
    assert_eq!(e, Fault::Exception.into());
    assert_eq!(ctrl.state(), State::Crashed);
    sim.run(ctrl.power_down(&sim)).unwrap();
    let f = file(&cfg, 0x2000);
    let img = image(&ctrl, &f);
    sim.run(ctrl.boot(&sim, &pci, &mut l, &img)).unwrap();
    assert_eq!(ctrl.state(), State::Running);
    assert_eq!(sim.with_device(|m, _| m.boots()), 2);
}
