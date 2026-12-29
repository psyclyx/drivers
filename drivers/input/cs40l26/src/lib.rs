//! # halos-cs40l26
//!
//! Cirrus Logic CS40L26A and CS40L27A haptic amplifiers. Supports the
//! I²C control port, HALO firmware, host and GPIO playback and serial audio.
//!
//! ## Layers
//!
//! [`wire`] checks chip settings, commands and timing. [`wseq`] edits power
//! sequences. [`I2cPort`] binds the bus. [`ctrl`] sequences power and HALO
//! boot using the `cirrus-dsp` family. [`effects`] and [`wave`] handle
//! waveforms. [`irq`] handles events and protection. [`asp`] configures the
//! audio serial port. [`calibration`] manages resonance, compensation,
//! load measurements and DVL coefficients.
//!
//! ## Who owns what
//!
//! The host supplies power, reset, bus, load limits, firmware and tuning.
//! Keep one [`Controller`] per amplifier. It borrows firmware metadata and
//! the caller's algorithm table while loaded. Reuse the sequence workspace
//! and bus staging buffer after calls. The caller assigns waveform slots,
//! retains effect IDs and updates indices following open-table deletion.
//!
//! ## Concurrency contract
//!
//! Serialize all calls in a sleepable control worker. Mask the parent GPIO
//! IRQ until [`Controller::service_irq`] finishes draining pending events.
//! No lock or bus access in the host's hard IRQ handler. PCM samples travel
//! directly over the ASP.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | validate platform settings |
//! | reset | `reset`, `start` | cs40l26_probe, part_num_resolve |
//! | handoff | `boot` | dsp_pre_config, fw_upload, dsp_config |
//! | configure | `sine`, `upload`, `map_gpio`, `gain` | sine_upload, owt_upload, map_gpi_to_haptic, set_gain |
//! | run | `play`, `start_stream`, `calibrate`, `service_irq` | vibe_start_worker, asp_start, handle_mbox_buffer |
//! | stop | `stop`, `stop_stream`, `shutdown` | vibe_stop_worker, asp_rx, pm_state_transition |
//! | suspend | `suspend`, `resume` | runtime PM |
//! | recover | `reset` then `start` | cold boot |
//!
//! ## Wiring it into a kernel
//!
//! Supply a client and a staging buffer to [`I2cPort::new`]. Release
//! reset, call `start`, then `boot` with matching firmware metadata and
//! coefficients. Wait for completion or stop each effect before modifying
//! its memory. Drain the event queue on IRQ and after a wake. Reset and
//! repeat initialization after failed or cancelled power transitions.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "cs40l26";
pub mod asp;
pub mod calibration;
pub mod ctrl;
pub mod dbc;
pub mod effects;
pub mod error;
pub mod i2c_port;
pub mod irq;
mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wave;
pub mod wire;
pub mod wseq;
pub use ctrl::{Boot, Config, Controller, Image, State, Timeouts};
pub use effects::{Calibration, Edge, Effect, Sine, Wave};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use i2c_port::I2cPort;
pub use irq::{Event, Report};
pub use wire::{FirmwareInfo, Limits, Part, Revision};
