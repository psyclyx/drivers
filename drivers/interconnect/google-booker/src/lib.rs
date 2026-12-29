//! # halos-google-booker
//!
//! Google Booker coherent interconnect reliability monitor.
//!
//! ## Layers
//!
//! [regs] names the 64-bit records visible through [smccc::Monitor].
//! [wire] describes node identity and error sources. [report] decodes CHI,
//! memory and ECC metadata. [Controller] manages discovery and rollback.
//!
//! ## Who owns what
//!
//! Supply the configuration base, node resources, permitted register banks
//! and a monitor conduit for the register service. The platform routes
//! interrupts and owns all fault escalation and machine policy.
//!
//! ## Concurrency contract
//!
//! Serialize calls through a shared monitor and process each interrupt
//! snapshot once. An [IrqHandle] borrows the discovered topology. Finish
//! draining or externally mask all four parent sources before stopping.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | bci_probe |
//! | handoff | discover | bci_init_dt |
//! | start | start | bci_init_irq |
//! | run | pending, take_irq | bci_irq_handler, handle_node_error |
//! | stop | stop | bci_remove |
//! | recover | restore | restore prior error reporting controls |
//!
//! ## Wiring it into a kernel
//!
//! Map the interrupt lines to [Interrupt] values. Call [Controller::start]
//! and use [IrqHandle::pending] to take a six-word snapshot. Service each
//! set bit once with [IrqHandle::take_irq]. Return unmapped logical IDs to
//! the platform for resolution. A failed start retains every possibly
//! modified control until [Controller::restore] succeeds.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod report;
pub mod wire;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Pending, Resource, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use report::{Detail, Record};
pub use wire::{Domain, Domains, Interrupt, Kind, Line, Node, Slot};
/// Diagnostic name.
pub const DEVICE: &str = "google-booker";
