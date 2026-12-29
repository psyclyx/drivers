//! # halos-exynos-lme
//!
//! Samsung LME 2.1 local motion estimation. A pair of luma images
//! feeds the hardware cache. The estimator writes signed X and Y
//! lanes, optional block costs and two rotating history surfaces.
//!
//! ## Layers
//!
//! [Layout] describes block rounding and byte sizes. [Job] binds those
//! requirements to caller memory. [Controller] owns one COREX bank
//! and the direct controls of an exclusive LME instance.
//!
//! ## Who owns what
//!
//! The caller maps the register window, supplies pinned DMA objects and
//! implements [Resources]. [blit::Engine] exposes only idle storage.
//! Both rotating history buffers belong to the same frame ticket.
//!
//! ## Concurrency contract
//!
//! Serialize submissions, recovery and bottom-half completion. Only
//! [IrqHandle::take_irq] runs independently. Forward snapshots once,
//! in order. Drain captured interrupts before reset or handoff.
//!
//! ## Lifecycle
//!
//! Call [Controller::start], submit and wait or poll, then stop.
//! A timeout retains the ticket until completion or reset. Keep all
//! mappings alive through confirmed stop or independent DMA isolation.
//!
//! ## Wiring it into a kernel
//!
//! Use one device address space for luma, motion and history. The
//! resource provider applies platform clocks and any secure attribution
//! needed by the DMA master after each reset.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "exynos-lme";

mod config;
mod ctrl;
pub mod error;
mod irq;
mod job;
mod program;
pub mod regs;
pub use config::{Bank, Config, Metrics, Resources, Timeouts, Tuning, Vote};
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{Completion, Events, Irq, IrqHandle};
pub use job::{Job, Layout, Order, Plane, Vector};
#[cfg(kani)]
mod proofs;
