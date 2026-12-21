//! Arm PL330 DMA controller with optional Exynos high-address words.
//!
//! ## Layers
//!
//! [`regs`] names the PrimeCell registers. [`wire`] decodes the
//! synthesized capabilities, checks request geometry and encodes
//! channel programs. [`Controller`] owns the debug port, event routing
//! and per-channel instruction memory. [`Port`] implements
//! [`dma::Channel`] for a reserved hardware thread.
//!
//! ## Who owns what
//!
//! The caller provides power, APB clock, resets, mappings and one
//! contiguous instruction buffer. The controller divides the buffer
//! into equal slots and publishes each generated program with a DMA
//! fence. Caller-owned payloads stay mapped through completion and
//! quiescence. Synchronize payloads before submission and after transfer
//! in the appropriate direction.
//!
//! ## Concurrency contract
//!
//! One controller owner serializes thread submissions, shutdown and
//! allocation. Several threads may transfer simultaneously. Only
//! [`IrqHandle::take_irq`] may run separately. Deliver the resulting
//! snapshot to [`Controller::on_irq`] and drain outstanding snapshots
//! before reassigning an event. Quiesce peripheral requests before stop.
//!
//! ## Lifecycle
//!
//! | Phase | Operation |
//! |---|---|
//! | attach | [`Controller::new`] |
//! | handoff / reset | [`Controller::start`] checks the PrimeCell and quiesces owned threads |
//! | configure | [`Controller::reserve`] or [`Controller::allocate`] |
//! | start | [`Controller::submit`] or a bound [`dma::Channel`] |
//! | stop | [`Controller::stop_channel`], release, [`Controller::stop`] |
//! | recover | stop the faulting channel or the whole controller |
//!
//! ## Wiring it into a kernel
//!
//! Hold the clocks throughout access. Set the ownership masks and bind
//! caller-resolved request lines. Map optional high address words
//! separately. For a peripheral, submit its transfer before it starts
//! requesting data. Use interrupts or [`Controller::wait`] per event.
//! Stop after a cancelled start before freeing any mapping.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Extension, Port, State, Timeouts, Token};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle, Notice};
pub use wire::{Binding, Capabilities, Phase, Program, Quirks, Thread};
/// Diagnostic component name.
pub const DEVICE: &str = "pl330";
