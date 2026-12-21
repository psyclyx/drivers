//! Samsung Exynos Characteristic Table (ECT).
//!
//! [Ect] borrows an immutable snapshot of the little-endian PARA image
//! from reserved memory. The caller supplies the snapshot and names of
//! hardware blocks. Lookups use offsets relative to the parent directory
//! and stop at the next record, independent of directory order.
//!
//! The root validates its index immediately. Each accessor checks the
//! requested block and table before returning a view. This permits
//! independent extensions in firmware. The parser performs no I/O.
//! Linux soc/google/ect_parser.c and include/soc/google/ect_parser.h.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
mod directory;
mod memory;
#[cfg(kani)]
mod proofs;
mod rates;
mod read;
mod thermal;
mod voltage;
pub use directory::{Block, Ect};
pub use memory::Timing;
pub use rates::{Clock, Domain, Level, Limits, Lock, Pll, Ratio};
pub use read::{Matrix, Words};
pub use thermal::{Mr4, Pid, Range};
pub use voltage::{Compensation, STEP_UV, Tables, Trim, Voltage};

/// Malformed table or unknown entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    /// Signature or declared total size is invalid.
    Header,
    /// Truncated field or payload.
    Short,
    /// Field sizes exceed the address space.
    Overflow,
    /// Invalid NUL-terminated UTF-8 name.
    Name,
    /// Offset aliases an index, lies outside its parent, or is shared.
    Offset,
    /// The requested key occurs more than once.
    Duplicate,
    /// Requested block or entry is absent.
    Missing,
    /// Unsupported field representation.
    Mode,
    /// Invalid table, group, or level index.
    Index,
    /// Inconsistent calibration values.
    Value,
}

/// Result of a checked ECT operation.
pub type Result<T> = core::result::Result<T, Error>;
