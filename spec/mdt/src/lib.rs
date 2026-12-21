//! Qualcomm peripheral image metadata (MDT) and split firmware.
//!
//! linux: drivers/soc/qcom/{mdt_loader,peripheral-loader}.c and
//! include/linux/soc/qcom/mdt_loader.h. [`Image`] borrows a little-endian
//! ELF header and program table. [`Layout`] measures the load region.
//! Provide segment storage and a relocation address to [`Layout::place`]
//! to obtain a sorted, non-overlapping [`Plan`]. [`Plan::metadata`] borrows
//! the two signed ranges to publish to the secure monitor.
//!
//! The caller owns image selection, the host-to-physical mapping, all
//! destination buffers, secure monitor authorization and synchronization.
//! This parser performs structural checks. Signature and hash validation
//! belong to the secure firmware.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod elf;
mod place;
#[cfg(kani)]
mod proofs;
pub use elf::{Class, Header, Image, Program};
pub use place::{Layout, Metadata, Plan, Relocation, Segment, Storage};

/// Qualcomm MDT type field within ELF p_flags.
pub const TYPE_MASK: u32 = 7 << 24;
/// Authentication hash segment type.
pub const TYPE_HASH: u32 = 2 << 24;
/// Relocatable segment flag.
pub const RELOCATABLE: u32 = 1 << 27;
/// ELF loadable segment type.
pub const PT_LOAD: u32 = 1;
/// MDT image extent rounding granularity.
pub const PAGE: u64 = 4096;

/// Metadata or placement error.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Invalid ELF magic, identification or header size.
    Header,
    /// Unsupported class, byte order or version.
    Class,
    /// Invalid or missing program table.
    Programs,
    /// Invalid section table for a full ELF file.
    Sections,
    /// No memory-backed load segments.
    Empty,
    /// Impossible load size or alignment at program index.
    Segment(u16),
    /// Address or offset overflow at program index.
    Range(u16),
    /// Missing or incorrectly sized program payload.
    Part(u16),
    /// Invalid metadata prefix or missing or ambiguous hash range.
    Metadata,
    /// Size or endpoint cannot be represented.
    Overflow,
    /// Relocation base absent, unnecessary or misaligned.
    Relocation,
    /// Destination overlaps an earlier load.
    Overlap(u16),
    /// Insufficient caller storage.
    Storage,
}

/// MDT parse result.
pub type Result<T> = core::result::Result<T, Error>;
