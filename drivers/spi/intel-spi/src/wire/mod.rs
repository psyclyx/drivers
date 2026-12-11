//! Pure codecs: the sequencers' control words and block arithmetic
//! ([`cycle`]), the flash descriptor, regions, permissions, protected
//! ranges and partition ([`desc`]), and the operation table ([`ops`]).
//! Usable on their own, by a firmware-image tool or a fuzzer.

pub mod cycle;
pub mod desc;
pub mod ops;

pub use cycle::{FCycle, Preop};
pub use desc::{Access, DescError, Descriptor, Layout, Partition, ProtectedRange, Region};
pub use ops::{Dir, Exec, MemOp, OpRow};
