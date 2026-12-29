//! # halos-cdm
//!
//! Qualcomm camera command dispatcher instruction words.
//!
//! ## Layers
//!
//! [`command`] checks register, count, DMA and opcode fields. [`stream`]
//! encodes and parses sequences for CDM, TFE and OPE clients.
//!
//! ## Who owns what
//!
//! The caller retains its word slices and the buffers addressed by
//! instructions. No allocation or device effects occur here.
//!
//! ## Lifecycle
//!
//! Build a command list in host-order dwords, complete it with any required
//! event operations, then copy it into the dispatcher's DMA buffer as
//! little-endian words. The dispatcher controls submission and retirement.
//!
//! ## Wiring it into a kernel
//!
//! Pass camera-relative byte offsets to register operations. Resolve DMA
//! windows in the dispatcher's IOMMU domain. Parsing validates individual
//! instruction structure. The submitter must authorize register targets,
//! indirect buffers and event masks.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "cdm";

pub mod command;
#[cfg(kani)]
mod proofs;
pub mod stream;
pub use command::{Command, Composite, Dmi, Interrupt, Span};
pub use stream::{Builder, Decoder, decode, validate, words};

/// Malformed instruction or stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Unknown instruction, including software-only opcodes.
    Opcode(u8),
    /// A reserved bit was set.
    Reserved,
    /// Register offset not aligned or outside the 24-bit aperture.
    Register(u32),
    /// Invalid count, size or stride.
    Length,
    /// Unaligned or unrepresentable DMA address range.
    Address,
    /// Value exceeds its field.
    Field,
    /// Missing instruction words.
    Truncated,
    /// Insufficient output space. No part of the request was written.
    Capacity,
}
/// Result of validating, writing or reading an instruction.
pub type Result<T> = core::result::Result<T, Error>;
