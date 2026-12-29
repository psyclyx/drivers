//! # halos-coresight-tgu
//!
//! CoreSight trigger generation unit (TGU).
//!
//! ## Layers
//!
//! [`wire::Program`] checks the shape of a complete trigger sequence.
//! [`Controller`] owns the AMBA component while armed. [`IrqHandle`]
//! captures the status of a rising edge for the owner to consume.
//!
//! ## Who owns what
//!
//! The host supplies a permitted 4 KiB mapping, clock votes, trigger
//! inputs and output wiring, and the implemented [`Limits`]. The program
//! is caller-owned. It contains hardware-specific signal selections and
//! conditions. Its lifetime includes suspend and resume.
//!
//! ## Concurrency contract
//!
//! Serialize the controller and use a distinct handle per connected
//! interrupt. Mask and synchronize those lines before suspend or stop.
//! The host owns edge acknowledgement at the interrupt controller.
//! Never share a programming window with another trace agent.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | tgu_probe |
//! | configure | Program::group, Program::condition, Program::compare | set_group_store, set_condition_store, set_select_store, set_timer_store, set_counter_store |
//! | run | start, irq_handle, on_irq | enable_tgu_store, tgu_irq_handler, tgu_irq_thread_handler |
//! | stop | stop, suspend | reset_tgu_store |
//! | recover | resume | enable_tgu_store |
//!
//! ## Wiring it into a kernel
//!
//! Program downstream routes before enabling triggers. Start acquires an
//! idle component and installs the complete image before setting enable.
//! Set up IRQ handlers and drain stale edges at the host before unmasking.
//! On a failed start, stop to release a possible partial claim. Resume
//! replays the image and invalidates all old interrupt handles.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, Irq, IrqHandle, State, Status};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Limits, Program};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-tgu";
