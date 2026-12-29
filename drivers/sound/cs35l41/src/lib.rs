//! # halos-cs35l41
//!
//! Cirrus Logic CS35L41 smart amplifier with SPI control, ASP audio and
//! optional CSPL speaker protection.
//!
//! ## Layers
//!
//! [`wire`] checks PCM framing, clocks and boost settings. [`otp`] decodes
//! factory trims. [`SpiPort`] implements the `cirrus_dsp` register bus.
//! [`ctrl`] sequences power and audio routing. [`dsp`] handles HALO firmware
//! and CSPL. [`ramp`] prepares and verifies two-stage PCM ramps.
//! [`update`] handles acknowledged events and live parameter changes.
//! [`irq`] acknowledges protection events and DSP notifications.
//!
//! ## Who owns what
//!
//! The host supplies the serial bus, reset GPIO, supplies, clocks, slot
//! assignment, speaker limits and trusted tuning. [`Controller`] represents
//! one amplifier. Keep independent controllers for separate chips. Use a
//! single reset owner when devices share a reset signal.
//!
//! ## Concurrency contract
//!
//! Control is exclusive and asynchronous. PCM and monitor data travel on
//! the serial port. Only the control worker touches SPI. Mask the parent
//! GPIO interrupt in the hard IRQ and defer [`Controller::service_irq`].
//! Program a muted stream before enabling the signal source.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | validate configuration |
//! | handoff / reset | `reset`, `start` | cs35l41_probe, otp_unpack |
//! | configure | `configure`, `boot_dsp` | set_pdata, pcm_hw_params, wm_adsp_load |
//! | start | `play` | dsp_load_ev, main_amp_event |
//! | run | `volume`, `ramp`, `mute`, `service_irq` | set_vol, mute_amp, cs35l41_irq |
//! | stop | `stop`, `shutdown` | main_amp_event, wm_halo_stop_core |
//! | suspend | `hibernate`, `wake` | enter_hibernate, exit_hibernate |
//! | recover | `reset` then `start` | cold reset and reapply settings |
//!
//! ## Wiring it into a kernel
//!
//! Provide the bus client and call `start` after releasing reset. Call
//! `configure` with an ASP stream. For protected playback, load firmware
//! and tuning while muted. Start the external clocks before `play` and keep
//! them active until `stop` finishes. Mute and assert hardware reset if
//! control is cancelled or a fault interrupts a protected register sequence.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "cs35l41";
pub mod ctrl;
pub mod dsp;
pub mod error;
pub mod irq;
pub mod otp;
mod power;
#[cfg(kani)]
mod proofs;
pub mod ramp;
pub mod regs;
pub mod spi_port;
pub mod update;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Options, Retries, State, Timeouts};
pub use dsp::{Command, FirmwareState};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::Irq;
pub use spi_port::SpiPort;
pub use wire::{Boost, Clock, Format, Level, Output, Reference, Sharing, Source, Stream, Tx};
