//! # halos-coresight-trbe
//!
//! Per-CPU Arm Trace Buffer Extension sink for authorized ETE instruction trace.
//!
//! ## Layers
//!
//! `wire` decodes capabilities and status and selects one contiguous fill
//! window. [`Controller`] programs CPU registers and owns the pinned buffer.
//!
//! ## Who owns what
//!
//! The host supplies an exclusive, pinned virtual mapping of the precise
//! backing handed to the controller and the host translation granule. Its
//! virtual address stays valid on this CPU through stop and any retry, even
//! if a register operation fails. Keep the mapping alive until the sink stops
//! or has been reset externally. The trace unit uses CPU virtual addresses.
//! The backing's bus address plays no role in programming it.
//!
//! ## Concurrency contract
//!
//! Serialize calls with CPU power management and the local source, with the
//! local PPI masked. The detached [`IrqHandle`] can test the PPI without
//! clearing it. Call [`Controller::on_irq`] promptly on the owning CPU, then
//! re-enable the PPI after successful service. On Arm the host must implement
//! `Fence::Full` with DSB SY and `TraceSync` with any CPU-specific repeat.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attached | [Controller::identify] | arm_trbe_probe_cpu |
//! | Running | [Controller::start] | trbe_enable_hw |
//! | Configured | [Controller::freeze], [Controller::on_irq] | arm_trbe_update_buffer, arm_trbe_irq_handler |
//! | Running | [Controller::rearm] | trbe_handle_overflow |
//! | Stopped | [Controller::stop] | arm_trbe_disable |
//!
//! ## Wiring it into a kernel
//!
//! Start a local buffer before starting the trace source. A full window
//! pauses the source at TRFCR. Drain the frozen capture and install a fresh
//! window with `rearm` before resuming. Stop the source before final teardown.
//! An abort or unrecoverable status leaves trace prohibited. Call `stop` to
//! disable the sink before returning the buffer.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, Irq, IrqHandle, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Action, Caps, Capture, Errata, Layout, Page, Status, Window};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-trbe";
