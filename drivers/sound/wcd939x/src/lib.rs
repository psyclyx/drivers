//! # halos-wcd939x
//!
//! WCD9395 SoundWire codec. Controls the headphone and earpiece paths,
//! Class H supplies, four analog converters, eight digital microphones
//! and four microphone supplies.
//!
//! ## Layers
//!
//! [`route`] validates the caller's SoundWire assignments against the
//! channels fixed by the peripheral. [`playback`] and [`capture`]
//! sequence audio paths. [`bias`] arbitrates microphone supplies. [`irq`]
//! services alerts. [`headset`] classifies the plug on the USB-C
//! connector and reads its buttons.
//!
//! ## Who owns what
//!
//! Provide power, reset GPIO, two independently enumerated links,
//! the macro configuration and a complete SoundWire schedule per
//! link. The transmit link carries all vendor registers. The receive
//! link carries playback channels. The codec owns the analog state,
//! microphone supply votes and interrupt mask. The USB-C audio switch
//! on the same die is a separate I2C device with its own driver.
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
//! | attach | [`Controller::new`] | wcd939x_probe |
//! | handoff | [`Links`] | wcd939x_bind |
//! | reset | [`Controller::reset`] | wcd939x_reset |
//! | configure | [`Controller::start`] | wcd939x_soc_codec_probe |
//! | start | [`Controller::play`], [`Controller::record`] | DAPM PRE_PMU and POST_PMU |
//! | run | [`Controller::interrupts`] | wcd939x_handle_post_irq |
//! | stop | [`Controller::stop`] | DAPM power down, wcd939x_unbind |
//! | recover | reset both links and rebind | wcd939x_event_notify |
//!
//! ## Wiring it into a kernel
//!
//! Pulse reset after enabling static rails. Start both managers and
//! resolve their client numbers. Start the codec and prepare transport
//! parameters for [`Signals::binding`]. Enable the external buck before
//! playback and keep it enabled through amplifier shutdown. After an
//! interrupted operation, mute, reset the codec and links, then
//! re-enumerate all clients.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "wcd939x";
pub mod bias;
pub mod capture;
pub mod ctrl;
pub mod error;
pub mod headset;
mod io;
pub mod irq;
pub mod playback;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod route;
mod supply;
pub use bias::{Bias, BiasMode};
pub use capture::{Adc, Capture, Input, Power};
pub use ctrl::{Config, Controller, Detected, Links, Revision, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use headset::{Button, Headset, Jack, Mux};
pub use irq::{Events, Interrupts};
pub use playback::{
    Clock, Crosstalk, Ear, EarSource, Headphone, Headphones, Mode, Playback, Stream,
};
pub use route::{Binding, Routes, Signals};
