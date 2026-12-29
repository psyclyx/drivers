//! # halos-sof
//!
//! A pure, verified, `no_std` host side for Sound Open Firmware on Intel
//! audio DSPs behind HD Audio (cAVS 1.5 to 2.5: Apollolake to Raptorlake;
//! ACE 1.x to 3.x: Meteorlake to Pantherlake): the parts of Linux
//! `sound/soc/sof` that talk to the hardware and the firmware, without the
//! kernel: the per-platform chip rows, DSP core power/reset/stall, the
//! ROM handshake and the HD Audio code-loader stream that downloads the
//! firmware, `FW_READY`, the IPC3 and IPC4 message channels (doorbells,
//! mailbox windows, replies, notifications), D0i3, and crash decode.
//! Topology, PCMs, DAIs, the ASoC/ALSA side, SoundWire, codecs and the
//! firmware itself are out of scope; the firmware file is the caller's
//! bytes.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | BAR 0 (HD Audio, as SOF uses it) and BAR 4 (the DSP) with Linux's names |
//! | [`wire`] | pure codecs: IPC3 and IPC4 headers and messages, firmware images (`XMan`, Reef, `$AE1`/`$AM1`), the ROM status register, oops dumps, the code loader's BDL |
//! | [`quirks`] | the `sof_intel_dsp_desc` rows ([`ChipInfo`]), the IPC doorbell layouts, the `pci-*.c` tables ([`Board`]) |
//! | [`dsp`] | core power, reset, stall (cAVS `ADSPCS`; ACE subsystem and primary core), as free functions over BAR 4 |
//! | [`loader`] | [`CodeLoader`] (the DMA memory) and the code-loader / ICCMAX stream programming |
//! | [`cldma`] | Skylake/Kabylake's code-loader DMA in the DSP BAR, fed a buffer at a time |
//! | [`ipc`] | [`Channel`]: the doorbells and mailboxes, sync submit and poll |
//! | [`ctrl`] | [`Config`], [`Timeouts`], [`Retries`], [`Controller`]: probe, boot, IPC4 library loading, IPC wrapper, D0i3, crash report, power down; [`IrqHandle`] |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements [`Mmio`](hw::Mmio) over BAR 0 and BAR 4,
//! [`DmaBuffer`](hw::DmaBuffer) for the code loader's memory,
//! [`PciConfig`](hw::PciConfig) for configuration space, and for the
//! `async` API [`Sleep`](hw::Sleep) + [`Diag`](hw::Diag) (+
//! [`Barrier`](hw::Barrier) for the boot, which publishes memory).
//!
//! * a [`Controller<M>`](Controller): both register handles, the
//!   configuration, the lifecycle state, what was detected (capabilities,
//!   stream counts, what the firmware said at boot), and the IPC
//!   [`Channel`] (mailbox offsets, the one outstanding request). No DMA
//!   memory.
//! * a [`CodeLoader<D>`](CodeLoader): the BDL and image buffers (and the
//!   ICCMAX pair), lent to [`Controller::boot`] and
//!   [`Controller::load_library`] and kept between boots as
//!   Linux keeps `cl_dmab` (`persistent_cl_buffer`).
//! * an [`IrqHandle`] (`Clone`) for an interrupt context.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability. There is one doorbell pair and
//! Linux serialises it with `tx_mutex` and `ipc_lock`; here every send and
//! receive goes through `&mut Controller`. The IPC is all register traffic
//! (the mailboxes are DSP SRAM behind BAR 4), so it needs no fence; the
//! boot's DMA (BDLs and payload) is fenced by the driver before the first
//! register write that can start the stream. The IRQ context only reads
//! `INTSTS`, masks `GIE` and reads the IPC status
//! ([`IrqHandle::take_irq`]); the owner calls [`Controller::on_irq`] and
//! [`Controller::poll`].
//!
//! ## Waiting
//!
//! [`Controller::submit`] and [`Controller::poll`] never wait or log:
//! `submit` reports a busy doorbell (`Ok(false)`, Linux's
//! `delayed_ipc_tx_msg`), `poll` handles one acknowledgement or firmware
//! message per call. The `async fn`s ([`probe`](Controller::probe),
//! [`boot`](Controller::boot), [`ipc`](Controller::ipc),
//! [`set_d0i3`](Controller::set_d0i3), [`load_library`](Controller::load_library),
//! [`power_down`](Controller::power_down))
//! wait only through `hw::wait` under labelled [`hw::Bound`]s from
//! [`Timeouts`] (Linux's values in [`Timeouts::LINUX`]).
//!
//! ## Lifecycle
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`] (no I/O); [`Config::for_pci`] | `hda_dsp_probe_early()`: the class check, `chip_info` |
//! | handoff | [`Controller::init_pci`]; [`Controller::probe`]: link reset cycle, capability list, stream counts, `init_chip`, processing pipe on | `hda_dsp_probe()`, `hda_init()`, `hda_dsp_ctrl_get_caps()`, `hda_dsp_ctrl_init_chip()` |
//! | reset | [`Controller::boot`]: `pre_fw_run` (clean power state), the ROM purge request and cores, the code-loader download (Skylake: core 0, the ROM, the CL DMA a buffer at a time) | `snd_sof_run_firmware()`, `hda_dsp_pre_fw_run()`/`mtl_dsp_pre_fw_run()`, `cl_dsp_init()`/`mtl_dsp_cl_init()`, `hda_cl_copy_fw()`, `hda_dsp_cl_boot_firmware_skl()` |
//! | configure | `FW_READY`, its windows (IPC3) or the fixed ones (IPC4), `post_fw_run`, IPC4 `FW_CONFIG` | `ipc3_fw_ready()`, `sof_ipc4_init()`, `hda_dsp_post_fw_run()`, `sof_ipc4_query_fw_configuration()` |
//! | start | [`State::Running`]: [`Controller::ipc`] / `submit`+`poll`, [`Controller::set_d0i3`], [`Controller::load_library`] | `sof_ipc_tx_message()`, the IRQ threads, `hda_dsp_set_power_state()`, `hda_dsp_ipc4_load_library()` |
//! | stop | [`Controller::power_down`] | `hda_dsp_remove()`, `hda_dsp_ctrl_stop_chip()` |
//! | recover | [`Escalation::Reboot`] after a panic: [`Controller::crash_report`], then `boot` (or [`boot_imr`](Controller::boot_imr)) again | `snd_sof_dsp_panic()`, `SOF_FW_CRASHED`, the next resume's boot |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe (PCI function in the pci-*.c tables, class 0x040100 or 0x040380):
//!   cfg  = Config::for_pci(PciKey::read_from(&pci))?            // None: not a SOF DSP
//!   ctrl = Controller::new(bar0, bar4, cfg)
//!   ctrl.init_pci(&pci)
//!   ctrl.probe(hal, &pci).await?
//!   image = Image::parse(&firmware_file, ImageKind::Ipc4, ctrl.chip().man4_fw_hdr_offset)?
//!   loader = CodeLoader::new(bdl_4k, image_buf)?                 // + .with_iccmax(..) on ICL/TGL
//!   ctrl.boot(hal, &pci, &mut loader, &image).await?
//!   lib = Ipc4Image::parse(&library_file, ctrl.chip().man4_fw_hdr_offset, id)?  // IPC4, not Skylake
//!   ctrl.load_library(hal, &mut loader, &lib).await?
//!
//! a message:
//!   n = ctrl.ipc(hal, Request::Ipc4 { header, payload }, &mut reply, &mut on_notification).await?
//!
//! interrupt (optional; otherwise poll from a timer):
//!   irq = handle.take_irq(); if ctrl.on_irq(irq) { while let Some(ev) = ctrl.poll(&mut buf)? { route(ev, &buf) } }
//!
//! errors:
//!   match ctrl.escalation(&e) { Escalation::Reboot => { log(ctrl.crash_report()); ctrl.boot(..).await? } .. }
//! ```
//!
//! ## Not implemented
//!
//! SoundWire, DMIC/SSP configuration beyond the SSP consumer bits
//! `cl_dsp_init()` sets; codecs and CORB/RIRB; the position buffer; D0i3 streaming flags;
//! runtime PM policy; the IPC4 telemetry/exception window decode; the
//! Atom/Broadwell SHIM DSPs. See the README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "sof";

#[cfg(test)]
extern crate std;

pub mod cldma;
pub mod ctrl;
pub mod dsp;
pub mod error;
pub mod ipc;
pub mod loader;
pub mod quirks;
pub mod regs;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use ctrl::{
    Caps, Config, Controller, CrashReport, Detected, Escalation, Firmware, Irq, IrqHandle,
    MAX_LIBRARIES, Retries, State, Timeouts, escalation, ignore_inbound,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use ipc::{Channel, Inbound, Mailbox, Notification, Panic, Reply, Request};
pub use loader::CodeLoader;
pub use quirks::{
    Board, Boot, ChipInfo, IpVersion, IpcLayout, IpcType, Quirks, board_for, quirks_for,
};
pub use wire::image::{Image, ImageKind, Ipc4Image};
