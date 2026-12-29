//! # halos-exynos-etr-miu
//!
//! Exynos ETR MIU bridge between a CoreSight sink and a USB bulk IN endpoint.
//!
//! ## Layers
//!
//! [`wire`] builds both USB alternate settings and the two DWC3 transfer
//! blocks. [`regs`] describes MIU registers. [`Controller`] sequences
//! [`Request`] callbacks and bounds hardware drain.
//!
//! ## Who owns what
//!
//! The caller supplies authorized trace routing, the two bus address
//! spaces, power and idle constraints and a reserved gadget endpoint.
//! Only the MIU descriptor ROM is programmed here. No CPU mapping of
//! the payload or the trace destination is needed.
//!
//! ## Concurrency contract
//!
//! Serialize all operations. Use the same idempotent resource provider
//! through recovery. A callback returns true after reaching the requested
//! state and false on refusal without effect. Interrupted callbacks may
//! have changed hardware. Keep all mappings pinned until stop succeeds.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | etr_miu_init |
//! | bind | [`Controller::bind`] | etr_miu_function_bind |
//! | alternate | [`Controller::set_alt`] | etr_miu_function_set_alt |
//! | drain | [`Controller::drain`] | drain_store |
//! | stop | [`Controller::stop`] | etr_miu_function_disable, etr_miu_function_unbind |
//!
//! ## Wiring it into a kernel
//!
//! Keep the function unavailable until the platform authorizes trace
//! output. Use [`Function::descriptors`] for the composite USB function.
//! An endpoint request supplies a physical DWC3 endpoint and descriptor
//! address for external ring setup. The trace request supplies the ETR
//! peer aperture. Stop the trace sources and sink before releasing it.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Request, Resource, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Function, Link, Ports};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-etr-miu";
