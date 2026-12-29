//! # halos-wcd937x
//!
//! WCD9370 and WCD9375 SoundWire codec. Controls the analog
//! playback and microphone paths, Class H supplies, headset and
//! button detection, and impedance measurement.
//!
//! ## Layers
//!
//! [`route`] validates the caller's SoundWire assignments.
//! [`playback`] and [`capture`] sequence audio paths. [`bias`]
//! arbitrates microphone bias. [`irq`], [`headset`] and
//! [`impedance`] implement headset services. [`supplies`] handles
//! shared static rails and demand-powered playback.
//!
//! ## Who owns what
//!
//! Provide power, reset GPIO, two independently enumerated links,
//! the macro configuration and a complete SoundWire schedule per
//! link. The transmit link carries all vendor registers. The receive
//! link carries playback channels. The codec owns the analog state,
//! microphone bias votes and interrupt mask.
//!
//! ## Concurrency contract
//!
//! Use a single mutable codec on a worker. The SoundWire manager
//! handles hard IRQ entry. Service peripheral alerts with the same
//! transmit bus after deferring to the worker. Keep the DSP and
//! macro path muted until the output amplifiers are ready.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | wcd937x_probe |
//! | handoff | [`Links`] | wcd937x_bind |
//! | reset | [`Controller::reset`] | wcd937x_reset |
//! | configure | [`Controller::start`] | wcd937x_soc_codec_probe |
//! | start | [`Controller::play`], [`Controller::record`] | DAPM PRE_PMU and POST_PMU |
//! | run | [`Controller::interrupts`] | wcd937x_handle_post_irq |
//! | stop | [`Controller::stop`] | DAPM power down, wcd937x_unbind |
//! | recover | reset both links and rebind | wcd937x_event_notify |
//!
//! ## Wiring it into a kernel
//!
//! Pulse reset after enabling static rails. Start both managers and
//! resolve their client numbers. Start the codec, arm headset detection
//! when required, and prepare transport parameters for the chosen
//! channels. Enable the external buck before playback and keep it
//! enabled through amplifier shutdown. After an interrupted operation,
//! mute, reset the codec and links, then re-enumerate all clients.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "wcd937x";
pub mod bias;
pub mod capture;
pub mod ctrl;
pub mod error;
pub mod gain;
pub mod headset;
pub mod impedance;
mod io;
pub mod irq;
pub mod playback;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod route;
pub mod supplies;
mod supply;
pub use bias::{Bias, BiasMode};
pub use capture::{Adc2, Capture, Power};
pub use ctrl::{Config, Controller, Detected, Links, State, Timeouts, Variant};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use gain::Output;
pub use headset::{Headset, Jack, JackEvent, Moisture, Mux};
pub use impedance::{Impedance, Load};
pub use irq::{Events, Interrupts, Protection};
pub use playback::{Ear, EarSource, Headphone, Mode, Playback};
pub use route::{Binding, Channel, Routes, Signals};
