//! # halos-qcom-hv-haptics
//!
//! The vibrator driver in PMIH010x (HAP530_HV). It makes up to 10 V for a
//! linear resonant actuator (LRA) and plays from SPMI or from an audio stream on
//! SoundWire. linux: drivers/input/misc/qcom-hv-haptics.c and
//! asoc/codecs/swr-haptics.c.
//!
//! ## Layers
//!
//! [`wire`] holds settings and encodings. [`Controller`] works on the three
//! SPMI pages. [`Link`] is the register interface of the same block on
//! SoundWire.
//!
//! ## Who owns what
//!
//! The caller owns the SPMI adapter, the SoundWire manager, the interrupt
//! and the waveform. The PMIC firmware owns the boost converter.
//!
//! ## Concurrency contract
//!
//! Serialize the calls of a controller, from thread context. There is no
//! DMA. SPMI and SoundWire cannot play at the same time: a [`Controller`]
//! makes the block ignore SoundWire while it plays.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | haptics_parse_dt |
//! | start | [`Controller::start`] | haptics_get_revision, haptics_hw_init |
//! | play | [`Controller::vibrate`], [`Controller::play`] | haptics_load_constant_effect, haptics_load_custom_effect, haptics_enable_play |
//! | interrupt | [`Controller::interrupt`] | fifo_empty_irq_handler |
//! | end of play | [`Controller::halt`] | haptics_erase |
//! | stop | [`Controller::stop`] | haptics_suspend_config |
//! | recover | `stop`, `start` | the same |
//!
//! ## Wiring it into a kernel
//!
//! Use `vibrate` for a constant buzz and end it with `halt` from a timer.
//! For a waveform enable the FIFO interrupt before `play` and call
//! `interrupt` with the same samples until it returns [`Event::Done`].
//! For audio call [`Controller::open_link`] once, then [`Link::prepare`],
//! configure the SoundWire port, and [`Link::start`].
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod link;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Controller, Event, Info, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use link::Link;
pub use wire::{Config, Pages, Rate, Shape};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-hv-haptics";
