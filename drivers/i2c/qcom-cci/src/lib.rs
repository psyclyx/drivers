//! # halos-qcom-cci
//!
//! Qualcomm camera control interface. Two independent camera I²C masters
//! share a command sequencer, reset completion and interrupt line.
//!
//! ## Layers
//!
//! [`wire`] encodes the timing registers and queue packets. [`ctrl`] owns
//! reset and recovery. [`queue`] handles the FIFO and interrupt split, and
//! [`Port`] implements [`i2c::I2c`] on one master.
//!
//! ## Who owns what
//!
//! The caller maps the controller and enables its domain, source clock
//! and pins. [`Controller`] owns the register handle and a small record of
//! each pending transfer. The caller owns all payload storage. Writes are
//! copied into command RAM during [`Controller::submit`]. For a read, pass
//! the same destination to every call of [`Controller::service`].
//!
//! ## Concurrency contract
//!
//! One transfer per master can run at a time. One consumer acknowledges
//! the shared IRQ. In split mode deliver every [`IrqHandle::take_irq`] result
//! to [`Controller::on_irq`] and service each indicated master. Serialize
//! threshold masking, rearming and reset with interrupt delivery. Use the
//! polled path exclusively during the asynchronous control operations.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | cci_probe |
//! | reset | [`Controller::start`] | cci_reset |
//! | configure | [`Controller::set_timing`] | cci_init |
//! | submit | [`Controller::submit`] | cam_cci_data_queue, cam_cci_read |
//! | complete | [`Controller::poll`], [`Controller::wait`] | cci_isr, cam_cci_burst_read |
//! | recover | [`Controller::recover`] | cam_cci_flush_queue |
//! | stop | [`Controller::stop`] | cci_halt |
//!
//! ## Wiring it into a kernel
//!
//! Build a [`Config`] for the actual input clock and enabled masters.
//! After [`Controller::start`] use [`Controller::port`] for ordinary
//! seven-bit transactions. Its [`i2c::batch::Sequencer`] binding arms
//! [`Operation::Batch`] with optional [`SyncPoint`] line synchronisation.
//! Recover a cancelled or
//! failed transfer before reusing its master. Stop before clock removal.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "qcom-cci";

mod adapter;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub mod regs;
pub mod wire;

pub use adapter::Port;
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use queue::{Irq, IrqHandle, Progress, Status};
pub use wire::{Master, Operation, Queue, Revision, Speed, SyncPoint, Timing, Write};
