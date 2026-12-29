//! # halos-nvme-spec
//!
//! The NVMe codecs every host shares, whatever carries its commands: the
//! 64-byte submission queue entry and the 16-byte completion, status
//! codes, Identify structures, Set/Get Features payloads, admin and NVM
//! command builders, SGL descriptors, the controller properties (`CAP`,
//! `VS`, `CC`, `CSTS`, `CRTO`) and the fabrics commands (Connect, Property
//! Get, Property Set). The PCIe driver (`halos-nvme`) puts these in memory
//! queues and registers; the NVMe/TCP host (`halos-nvme-tcp`) puts them in
//! capsules on a byte stream; a device model or a capture decoder reads
//! them with the same code.
//!
//! Names and values follow `include/linux/nvme.h` and the NVMe base and
//! fabrics specifications; every rule that is Linux's rather than the
//! specification's cites the function.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`sqe`] | the 64-byte Submission Queue Entry and its field accessors |
//! | [`cqe`] | the 16-byte Completion Queue Entry |
//! | [`status`] | status codes with Linux's constant names, fabrics codes |
//! | [`identify`] | Identify Controller / Namespace / NS list, LBA formats |
//! | [`features`] | Set/Get Features identifiers and payloads |
//! | [`admin`] | admin command builders and decoders (all but queue creation) |
//! | [`nvm`] | NVM command set builders and decoders (read, write, flush, ...) |
//! | [`sgl`] | SGL descriptors, including the fabrics subtypes |
//! | [`property`] | controller property offsets and layouts (`CAP`, `CC`, `CSTS`, ...) |
//! | [`fabrics`] | Connect, Connect data, Property Get/Set, NQNs |
//!
//! What is **not** here, because only a memory-based (PCIe) controller has
//! it: PRP lists, doorbells, the admin queue base registers, Create/Delete
//! I/O Queue (`halos-nvme`'s `wire::admin` and `regs`). What only NVMe/TCP
//! has (PDUs, digests) is `halos-nvme-tcp`'s `wire`.
//!
//! ## Who owns what
//!
//! Nothing here owns anything: every type is `Copy` data (or a view over a
//! caller's bytes through [`hw::ByteSource`]) and every function is pure.
//!
//! ## Concurrency contract
//!
//! No state, no locks, no atomics, no interior mutability.
//!
//! ## Waiting
//!
//! Nothing waits.
//!
//! ## Lifecycle
//!
//! Not a device driver; see `halos-nvme` (PCIe) and `halos-nvme-tcp` for the
//! hosts built on these codecs.
//!
//! All multi-byte fields are little-endian (NVMe base spec §1.6).

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

pub mod admin;
pub mod cqe;
pub mod fabrics;
pub mod features;
pub mod identify;
pub mod nvm;
pub mod property;
pub mod sgl;
pub mod sqe;
pub mod status;

#[cfg(kani)]
mod proofs;

pub use cqe::Cqe;
pub use identify::{ControllerIdentity, IdCtrl, IdNs, Lbaf, NamespaceIdentity, NsList};
pub use sgl::{SglDescriptor, SglType};
pub use sqe::Sqe;
pub use status::{Status, StatusCodeType};

/// An argument a codec rejected. The hosts fold these into their own
/// `Invalid` rows (`From` impls in `halos-nvme` and `halos-nvme-tcp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for the structure.
    BufferTooSmall {
        /// Bytes the structure needs.
        need: usize,
        /// Bytes the buffer has.
        have: usize,
    },
    /// A transfer of zero bytes (or not a multiple of the unit).
    EmptyTransfer,
    /// Too many (or zero) logical blocks for the 16-bit `NLB` field.
    BlockCount(u32),
    /// A Dataset Management range count outside 1..=256.
    RangeCount(u32),
    /// An NQN that is empty, longer than [`fabrics::Nqn::MAX`] bytes, or
    /// has a NUL at this position.
    NqnLength(usize),
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match *self {
            Self::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Self::EmptyTransfer => f.write_str("transfer has no bytes"),
            Self::BlockCount(n) => write!(f, "block count {n} outside 1..=65536"),
            Self::RangeCount(n) => write!(f, "range count {n} outside 1..=256"),
            Self::NqnLength(n) => write!(f, "NQN invalid at length {n} (1..=223 bytes, no NUL)"),
        }
    }
}

impl core::error::Error for Invalid {}
