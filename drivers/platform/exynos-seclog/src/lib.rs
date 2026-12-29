//! # halos-exynos-seclog
//!
//! Exynos monitor log registration and per-CPU record consumption.
//!
//! ## Layers
//!
//! [`wire`] describes the SMCCC reply, shared counters, physical pointers
//! and record format. [`Controller`] orders coherent memory accesses and
//! remembers the next record when a worker yields mid-batch.
//!
//! ## Who owns what
//!
//! The caller supplies the authorized contiguous reserved area, its
//! physical address as the DMA base, the hardware interrupt number and
//! the monitor conduit. Keep that area reserved until firmware reset,
//! including on a lost reply. The host decides which readers may see it.
//!
//! ## Concurrency contract
//!
//! One serialized consumer. Firmware publishes the write counter last
//! and may append while a batch is draining. The caller queues work on
//! a rising edge. Check for work again before sleeping. Discard scratch
//! output on error. Retry [`Fault::Changed`] with a fresh snapshot.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | exynos_seclog_request_region |
//! | start | [`Controller::register`] | exynos_seclog_probe |
//! | notify | [`Controller::on_irq`] | exynos_seclog_irq_handler |
//! | consume | [`Controller::pop`] | exynos_seclog_worker |
//! | reclaim | [`Controller::after_reset`] | host confirms end of firmware access |
//!
//! ## Wiring it into a kernel
//!
//! Use coherent or suitably uncached shared memory. The host and producer
//! own words in the same cache line. Install the handler before registering.
//! Drain ready CPUs under a caller-selected budget. A zero byte in a message
//! is data. Only expose the bytes within the returned length.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Entry, Loader, Report};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-seclog";
