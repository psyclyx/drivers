//! # halos-coresight-stm
//!
//! Arm CoreSight System Trace Macrocell, STM32 and STM500.
//!
//! ## Layers
//!
//! [`Controller`] owns the control and stimulus apertures. [`wire`]
//! packs port offsets, transfer widths and Open System Trace records.
//! [`regs`] defines the STM control registers.
//!
//! ## Who owns what
//!
//! The host assigns a unique [`coresight::TraceId`] and maps the
//! authorized control page and contiguous ports from channel zero.
//! Supply the actual number of usable ports. Supply metadata explicitly
//! for any Open System Trace messages. The host owns allocation and policy.
//!
//! ## Concurrency contract
//!
//! Serialize control calls against all producers. Producers on
//! independent ports may run concurrently if the mappings are Sync.
//! Serialize whole records on a shared port. Invariant transfers may lose
//! packets under load. Guaranteed transfers can stall the producer, so
//! select them only when the fabric can make progress.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | stm_probe, stm_fundamental_data_size |
//! | configure | start, ports | stm_enable_hw, stm_port_enable_hw |
//! | run | packet, basic, ost | stm_generic_packet, stm_data_write, __stm_trace |
//! | stop | stop | stm_disable_hw, coresight_timeout |
//! | recover | stop, start | stm_runtime_suspend, stm_runtime_resume |
//!
//! ## Wiring it into a kernel
//!
//! Start the sink and links first. Map each port as 256 bytes.
//! Enable native 64-bit writes only when the mapping implements a
//! single transaction for [`hw::Mmio::write64`]. The default uses
//! at most 32 bits. Quiesce producers and retry stop after cancellation
//! or timeout. Release the trace ID only once queued records have drained.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Caps, Config, Events, Metadata, Packet, Port, Producer, Timing};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-stm";
