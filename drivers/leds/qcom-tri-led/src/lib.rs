//! # halos-qcom-tri-led
//!
//! Qualcomm three-channel LED sink with independent PWM sources.
//!
//! ## Layers
//!
//! [`wire`] maps brightness, blink and breathing into [`pwm::Signal`].
//! [`Controller`] handles the sink enables, the optional two-channel
//! power request and the shared PWM provider.
//!
//! ## Who owns what
//!
//! The platform maps sink numbers to PWM channels and supplies periods.
//! Each controller owns only its configured enable bits. The PWM bank and
//! SPMI adapter are borrowed for a change. Start the bank first.
//!
//! ## Concurrency contract
//!
//! Serialize changes with all other PWM and sink operations. A canceled
//! change can leave a PWM active. Use `quiesce` to disconnect the LEDs
//! without the provider, then recover the PWM bank and call `stop`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpnp_tri_led_parse_dt |
//! | handoff | `start` | qpnp_tri_led_hw_init |
//! | configure | `wire::prepare` | qpnp_tri_led_set |
//! | start | `set`, `apply` | __tri_led_set |
//! | stop | `stop` | qpnp_tri_led_remove |
//! | recover | `quiesce` | gate current independently of the PWM |
//!
//! ## Wiring it into a kernel
//!
//! Pass the existing PWM provider and the same adapter to `apply` for
//! a grouped change. Unspecified sources stay active. Use `set` for a
//! single sink. LED polarity, pin multiplexing and physical color order
//! belong to the caller.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Source, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Mode, Setting};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tri-led";
