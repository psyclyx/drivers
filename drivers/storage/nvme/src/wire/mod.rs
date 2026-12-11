//! On-the-wire data: what the host and controller exchange through memory.
//!
//! Everything here is pure encode/decode over bytes and usable without the
//! rest of the driver: a device model, a fuzzer or a tool reading a memory
//! dump of a queue can decode entries with the same code the driver uses to
//! build them. Nothing here touches hardware, allocates or waits.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`sqe`] | the 64-byte Submission Queue Entry and its field accessors |
//! | [`cqe`] | the 16-byte Completion Queue Entry |
//! | [`status`] | status code decoding with Linux's constant names |
//! | [`identify`] | Identify Controller / Namespace / NS list, LBA formats |
//! | [`features`] | Set/Get Features identifiers and payloads |
//! | [`admin`] | admin command builders and decoders |
//! | [`nvm`] | NVM command set builders and decoders (read, write, flush, ...) |
//! | [`sgl`] | SGL descriptors |
//! | [`bytes`] | the byte-container abstraction the identify accessors read through |
//!
//! All multi-byte fields are little-endian (NVMe base spec §1.6, "byte
//! ordering").

pub mod admin;
pub mod bytes;
pub mod cqe;
pub mod features;
pub mod identify;
pub mod nvm;
pub mod sgl;
pub mod sqe;
pub mod status;

pub use bytes::{ByteSource, DmaBytes};
pub use cqe::Cqe;
pub use identify::{ControllerIdentity, IdCtrl, IdNs, Lbaf, NamespaceIdentity, NsList};
pub use sgl::{SglDescriptor, SglType};
pub use sqe::Sqe;
pub use status::{Status, StatusCodeType};
