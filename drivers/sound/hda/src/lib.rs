//! # pure-hda
//!
//! A pure, verified, `no_std` Intel High Definition Audio controller and
//! codec driver: the hardware knowledge of Linux `sound/hda/core/`
//! (`controller.c`, `stream.c`, `device.c`), `sound/hda/common/`
//! (`controller.c`, `codec.c`, `auto_parser.c`), `sound/hda/controllers/intel.c`
//! and the generic codec parser `sound/hda/codecs/generic.c`, without the
//! kernel: no ALSA PCM or control layer, no `snd_card`, no regmap, no
//! workqueues, no jack or runtime-PM machinery. Every register sequence,
//! timeout, quirk table and fallback policy is Linux's and is cited where
//! it is used.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`regs`] | the controller register map with Linux's `AZX_REG_*`/`SD_*` names, the stream descriptor block as a window, the Skylake capability structures |
//! | [`wire`] | CORB verbs, RIRB responses, BDL entries, the stream format word, codec parameter decoders, pin default configurations, control payloads; pure, usable alone |
//! | [`cmd`] | the CORB producer, the RIRB consumer with per-codec response matching, the unsolicited queue, the immediate command interface (sync) |
//! | [`ctrl`] | `Config`/`Timeouts`, the async control path: link reset, chip init, codec probing, verb execution with Linux's fallbacks, interrupt summary, stream start/stop with `SSYNC` |
//! | [`stream`] | one stream descriptor: BDL construction from `Segment`s, reset/setup, position by `LPIB`/position buffer/VIA/AMD methods, the IRQ timing check |
//! | [`codec`] | the widget tree in caller storage, the pin parser, DAC→pin and pin→ADC path search, path activation, power, converter setup, auto-mute, the fixup table shape |
//! | [`quirks`] | `azx_ids` (155 rows + vendor fallbacks) as `DriverType` + `DriverCaps`, the denylist, position-fix and probe-mask lists, the policy functions |
//! | [`error`] | the error type |
//!
//! ## Who owns what
//!
//! The caller implements three traits from `pure-hw`: [`Mmio`](hw::Mmio)
//! over BAR0, [`DmaBuffer`](hw::DmaBuffer) over memory the controller
//! can reach, and [`Hal`](hw::Hal) for the clock, sleeping, barriers
//! and logging. Every mutable piece of driver state is a value the caller
//! owns and can protect however it likes:
//!
//! * one [`Controller<H>`](ctrl::Controller): the register handle, the
//!   CORB/RIRB page ([`cmd::CommandIo`]), the position buffer, the codec
//!   mask and the command-mode state (polling, single-command). Driven by
//!   one task; every verb goes through it.
//! * one [`Stream<M, D>`](stream::Stream) per stream descriptor in use,
//!   each owning its BDL memory and a window over its 0x20-byte register
//!   block; owned by whoever drives that stream. The shared registers a
//!   start needs (`INTCTL`, `SSYNC`, `WALLCLK`, `DPLBASE`) are touched only
//!   through the controller's `prepare_stream`/`start_streams`/`stop_streams`.
//! * one [`Codec<N>`](codec::Codec) per codec address, `N` widgets inline,
//!   plus a [`Paths<P>`](codec::Paths) store for the parsed paths: plain
//!   data built by `Codec::probe` and the pure parsers, consumed by the
//!   `codec::init` verbs.
//! * all audio payload memory, as `hw::Segment`s; the driver only
//!   writes their addresses into BDL entries.
//!
//! ## Concurrency contract
//!
//! There is no lock, atomic or interior mutability in this crate. Every
//! mutation takes `&mut self`. `Controller::exec_verb` polls the RIRB
//! itself (Linux's polling mode); an interrupt handler that also calls
//! `Controller::handle_irq` cannot run concurrently with a verb in flight,
//! which the `&mut` borrow makes a compile-time fact. Streams never touch
//! the controller's registers, so a stream owner and the control task need
//! no coordination beyond the start/stop calls.
//!
//! Memory ordering is the driver's job: every CORB entry is published with
//! the [`Fence::DmaWrite`](hw::Fence) Linux's `writew()` implies, every
//! RIRB read is preceded by the `Fence::DmaRead` of its `rmb()`, every
//! BDL is `sync_for_device`d before `SD_BDLPL` is written. The caller only
//! implements the fences.
//!
//! ## Waiting
//!
//! Data-path methods ([`cmd::CommandIo::send`], [`cmd::CommandIo::update_rirb`],
//! [`stream::Stream::position`], [`stream::Stream::ack_irq`]) never wait.
//! Control-path methods are `async fn` and yield only through
//! [`Sleep::sleep`](hw::Sleep::sleep); every wait is bounded by a
//! [`ctrl::Timeouts`] value taken from Linux and carried in
//! [`Config::timeouts`](ctrl::Config::timeouts).
//!
//! ## Lifecycle
//!
//! The stages every driver in this workspace shares, in HDA's words:
//!
//! | Stage | Here | Linux |
//! |-------|------|-------|
//! | attach | [`Controller::new`](ctrl::Controller::new) (reads `GCAP`, `VMIN/VMAJ`; writes nothing) | `azx_first_init()` up to `azx_init_pci()` |
//! | handoff | [`init_pci`](ctrl::Controller::init_pci) (the probe-time configuration-space writes: `TCSEL`, the ATI/NVIDIA/SCH snoop bits; HDA has no firmware handoff) | `azx_init_pci()` |
//! | reset | [`reset_link`](ctrl::Controller::reset_link) (part of `init_chip`) | `snd_hdac_bus_reset_link()` |
//! | configure | [`init_chip`](ctrl::Controller::init_chip), [`probe_codecs`](ctrl::Controller::probe_codecs), [`Codec::probe`](codec::Codec::probe), the `codec` parsers and `codec::init`, [`prepare_stream`](ctrl::Controller::prepare_stream) | `azx_init_chip()`, `azx_probe_codecs()`, `snd_hdac_device_init()`, `snd_hda_gen_parse_auto_config()`/`snd_hda_gen_init()`, `azx_pcm_prepare()` |
//! | start | [`start_streams`](ctrl::Controller::start_streams) + [`codec::init::setup_stream`] | `azx_pcm_trigger(START)`, `snd_hda_codec_setup_stream()` |
//! | stop | [`stop_streams`](ctrl::Controller::stop_streams), [`stop_chip`](ctrl::Controller::stop_chip), [`shutdown`](ctrl::Controller::shutdown) | `azx_pcm_trigger(STOP)`, `snd_hdac_bus_stop_chip()`, `__azx_shutdown_chip()` |
//! | recover | the fallbacks inside [`exec_verb`](ctrl::Controller::exec_verb) (polling mode, bus reset, single-command mode); [`bus_reset`](ctrl::Controller::bus_reset) | `azx_rirb_get_response()`, `snd_hda_bus_reset()` |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! probe:
//!   cfg  = Config::for_pci_config(&pci_config)?                // azx_ids row, subsystem, denylist, Timeouts::LINUX
//!   ctrl = Controller::new(bar0, ring_page, Some(posbuf), cfg)?
//!   ctrl.init_pci(&pci_config);                                // azx_init_pci: TCSEL, snoop
//!   ctrl.init_chip(hal, true).await?                          // link reset, CORB/RIRB, interrupts
//!   mask = ctrl.probe_codecs(hal).await?
//!   codec = Codec::<32>::probe(hal, &mut ctrl, cad).await?    // parameters, pin configs, connections
//!   cfg   = AutoPinConfig::parse(&codec, &[], flags); cfg.prefer_hp_primary()
//!   out   = path::parse_output_paths(&codec, &cfg, &mut paths, None)?
//!   inp   = path::parse_input_paths(&codec, &cfg, &mut paths, None)?
//!   init::set_power_state(hal, &mut ctrl, &codec, PowerState::D0).await?
//!   init::init_outputs(hal, &mut ctrl, &codec, &cfg, &out, &mut paths).await?
//!
//! playback:
//!   idx = ctrl.stream_index(Direction::Playback, 0)?; s = ctrl.stream(bar0, idx, bdl_page)?
//!   fmt = StreamFormat::pcm(2, 16, 48000)?
//!   ctrl.prepare_stream(hal, &mut s, &segments, geometry, fmt, false).await?
//!   init::setup_stream(hal, &mut ctrl, cad, dac, s.tag(), 0, fmt, false).await?
//!   ctrl.start_streams(hal, &mut [&mut s]).await?
//!
//! interrupt handler:
//!   match ctrl.handle_irq(hal) { Handled { streams, .. } => for each bit: s.ack_irq(); s.position_ok(ctrl.wallclk(), ctrl.posbuf(), ..) .. }
//!   while let Some(u) = ctrl.take_unsol() { jack detect: init::read_pin_sense(..) ; automute_decision ; apply_automute }
//!
//! stop: ctrl.stop_streams(hal, &mut [&mut s]).await?; init::cleanup_stream(..); ctrl.shutdown(hal).await?
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
// Cohesion pass 4: this crate still calls the pre-label `hw::wait_*` shims.
// Phase 3 moves it to `hw::wait::{until, field, bit}` and drops this allow.
#![allow(deprecated)]
/// This crate's device name: what `log!` lines and `hw` events from it
/// are tagged with.
pub const DEVICE: &str = "hda";

#[cfg(test)]
extern crate std;

pub mod cmd;
pub mod codec;
pub mod ctrl;
pub mod error;
pub mod quirks;
pub mod regs;
pub mod stream;
pub mod wire;

#[cfg(kani)]
mod proofs;

pub use cmd::CommandIo;
pub use codec::{AutoPinConfig, Codec, NidPath, Paths};
pub use ctrl::{CmdMode, Config, Controller, IrqStatus, Timeouts};
pub use error::{Error, Invalid, Result, Unsupported, Wait};
pub use hw::{PciId, Segment};
pub use quirks::{Board, DriverCaps, DriverType, PositionFix, board_for};
pub use stream::{BdlOptions, Direction, PeriodGeometry, Stream, StreamInfo, StreamLayout};
pub use wire::{BdlEntry, Response, StreamFormat, Verb};
