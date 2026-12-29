//! # halos-coresight-link
//!
//! Arm AMBA Trace Bus links used by the SoC-400 and SoC-600 fabrics.
//!
//! ## Layers
//!
//! [`Routes`] counts shared paths through static and programmable
//! links. [`Controller`] owns a dynamic funnel or replicator. [`Funnel`]
//! selects input timing, arbitration and retained inputs. [`regs`]
//! defines the two link layouts.
//!
//! ## Who owns what
//!
//! The host owns the topology, clocks and path ordering. Give each
//! dynamic link one 4 KiB window. Static links need only [`Routes`].
//! A dynamic link holds a CoreSight claim until suspend or stop.
//!
//! ## Concurrency contract
//!
//! Serialize all local users of a link. Acquire an input for each path
//! through a funnel, or an output for each path through a replicator.
//! Only the first and last users change port state. No interrupts.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | funnel_probe, replicator_probe |
//! | configure | start | dynamic_replicator_reset, exynos_etm_funnel_init |
//! | run | acquire, release | funnel_enable, replicator_enable, funnel_disable, replicator_disable |
//! | stop | suspend, stop | funnel_runtime_suspend, replicator_runtime_suspend |
//! | recover | resume | restore the claimed ports after clock or power loss |
//!
//! ## Wiring it into a kernel
//!
//! Start with upstream sources quiescent. Enable a path from sink to
//! source. Disable in reverse. A failed control update retains the
//! previous counts. Quiesce the sources and retry stop before releasing
//! a mapping. Quiesce before suspend and restore downstream links first.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Identity, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Funnel, Routes};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-link";
