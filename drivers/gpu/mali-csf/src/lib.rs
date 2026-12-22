//! Arm Mali GPUs with a command stream frontend (CSF), architecture 11:
//! the Mali-G715 (tTUx) of the Pixel 9 Pro.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "mali-csf";

#[cfg(test)]
extern crate std;

pub mod chip;
mod config;
mod ctrl;
mod error;
mod fault;
pub mod fw;
pub mod heap;
pub mod iface;
mod irq;
pub mod jobs;
pub mod mmu;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod request;
pub mod sched;
pub mod slots;
pub mod wire;
pub use chip::Chip;
pub use config::{Config, Timeouts};
pub use ctrl::{Controller, Rails, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use irq::{GpuEvents, GpuIrqHandle, JobIrqHandle, MmuIrqHandle, PageFaults};
pub use power::Escalation;
