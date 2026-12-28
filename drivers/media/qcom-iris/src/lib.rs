//! # pure-qcom-iris
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-iris";
pub mod error;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub mod regs;
pub use regs::Sources;
#[cfg(kani)]
mod proofs;
pub mod sizes;
