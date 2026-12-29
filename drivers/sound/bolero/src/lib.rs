//! # halos-bolero
//!
//! LPASS digital codec 2.x, from Bolero 2.0 to LPASS CDC 2.8. The receive, transmit and voice activation
//! macros share frame clocks and microphones. Each SoundWire host can be
//! kept alive independently while an analog codec receives control traffic.
//!
//! ## Layers
//!
//! [`Windows`] separates the three byte-wide register files. A single
//! [`Controller`] arbitrates the clock mux, digital microphone dividers and
//! shared receive processing blocks. Resource votes use [`lpass_clock`].
//!
//! ## Who owns what
//!
//! The platform supplies power, LPASS service recovery, mappings, pin states,
//! clock IDs and one stable clock manager slot. It owns sample memory, DSP
//! streams, SoundWire schedules and external codecs. The controller owns all
//! digital codec register writes. No register here publishes memory.
//!
//! ## Concurrency contract
//!
//! Serialize operations and preserve the assigned clock slot. Start a link
//! before touching its manager. Drain and stop the manager before releasing
//! its link. Dispatch [`Controller::advance`] at the returned deadlines.
//! If a transition is cancelled, or a transport operation fails, reset
//! the subsystem and clock provider before reusing the controller.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | bolero_probe |
//! | Handoff | [`Controller::start`] | bolero_soc_codec_probe |
//! | Reset | [`Controller::offline`] | bolero_ssr_down |
//! | Configure | [`Controller::receive_link`], [`Controller::capture_link`] | rx_swrm_clock, va_swrm_clock |
//! | Start | [`Controller::play`], [`Controller::record`] | rx_macro_enable_interp_clk, tx_macro_enable_dec |
//! | Retain | [`Controller::suspend`], [`Controller::resume`] | bolero_runtime_suspend, bolero_runtime_resume |
//! | Stop | [`Controller::stop`] | bolero_soc_codec_remove |
//! | Recover | [`Controller::start`] after provider reset | bolero_ssr_up |
//!
//! ## Wiring it into a kernel
//!
//! Apply caller-selected pad settings and start the LPASS service first.
//! Bring up the links, enumerate peripherals and set their schedules. Start
//! playback muted and apply [`Controller::mute`] on the analog PA event.
//! For capture, service [`Progress::release_holds`] in the analog codec and
//! then acknowledge those channels. Stop streams before the links. After
//! a subsystem restart, rebuild routes and reload filter coefficients.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "bolero";
mod capture;
mod clock;
mod ctrl;
pub mod dma;
pub mod error;
mod filter;
mod io;
mod playback;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use capture::{Adaptive, Capture, Corner, Decimator, Input, Mode, Progress, Tuning};
pub use ctrl::{
    Bank, Bcl, Config, Controller, Detected, Divider, Family, Root, State, Timeouts, Version,
    rate_code,
};
pub use dma::Dma;
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use filter::{Echo, Filter, Iir, Tap};
pub use io::Windows;
pub use playback::{
    Aux, Channel, Headphone, Mix, Output, Playback, Sidetone, Source, dma_input, impedance_gain,
};
