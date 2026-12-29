//! # halos-exynos-smfc
//!
//! Samsung standalone JPEG hardware accelerator.
//!
//! ## Layers
//!
//! [`image`] describes memory packing and crops. [`wire`] checks DMA,
//! JPEG selectors and table uploads. [`ctrl`] owns reset and the watchdog.
//! [`io`] manages submissions and output leases. [`irq`] snapshots both
//! codec engines. [`regs`] maps the hardware.
//!
//! ## Who owns what
//!
//! [`Controller`] owns a register handle and disjoint input and output
//! mappings. Each [`Job`] leases both until [`Controller::release`] or
//! a successful reset. Camera flow control requires a synchronized
//! external producer. The caller owns its mappings, clocks, power,
//! bandwidth votes, IRQ dispatch and JPEG parse scratch space.
//!
//! ## Concurrency contract
//!
//! Serialize owner calls. Use one [`IrqHandle`] to mask and capture a
//! completion, then apply it once via [`Controller::on_irq`]. Drain IRQ
//! work before a reset, new submission or switch to polling. Do not poll
//! while another context captures interrupts.
//!
//! ## Lifecycle
//!
//! | Stage | Rust | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | exynos_smfc_probe |
//! | Reset | [`Controller::start`] | smfc_hwconfigure_reset |
//! | Configure and start | [`Controller::submit_encode`], [`Controller::submit_decode`] | smfc_m2m_device_run |
//! | Retire | [`Controller::poll`], [`Controller::release`] | smfc_hwstatus_okay |
//! | Abort | [`Controller::recover`] | smfc_hwconfigure_reset |
//! | Quiesce | [`Controller::stop`] | reset and interrupt disable |
//!
//! ## Wiring it into a kernel
//!
//! Power the engine, map the codec aperture, enable its clock gates
//! and install the two 32-bit DMA mappings before start. A timed-out
//! wait preserves the active lease. Resume waiting or stop the upstream
//! camera and recover before recycling memory. On surprise removal,
//! revoke DMA externally before reclaiming either mapping.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "exynos-smfc";

pub mod ctrl;
pub mod error;
pub mod image;
pub mod io;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, State, Timeouts, Variant};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use image::{Address, Format, Image, Plane, Rect};
pub use io::{CameraInput, Completion, Job};
pub use irq::{Irq, IrqHandle};
pub use jpeg::{Sampling, Tables};
pub use wire::{Bursts, Decode, Encode, Layout, Quantization, Stream, Thumbnail, capacity};
