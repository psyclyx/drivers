//! Arm Mali GPUs with a command stream frontend (CSF), architecture 11:
//! the Mali-G715 (tTUx) of the Pixel 9 Pro.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "mali-csf";

pub mod iface;
pub mod regs;
