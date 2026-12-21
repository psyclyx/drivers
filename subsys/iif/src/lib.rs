//! Google direct inter-IP fences.
//!
//! Linux's direct IIF backend uses two coherent DMA tables and a range
//! of 1024 fence IDs per producer. [Manager] owns an explicitly granted
//! subset of those ranges. [Submission] tracks a command's references
//! until completion, rejection before publication or processor reset.
//!
//! Serialize the owner. Keep both tables mapped and all participating
//! processors powered across submissions, completion and unblock delivery.
//! A processor normally updates its own signal entries. The host may
//! substitute only after that processor is quiescent. Always publish the
//! wait table before ringing a processor's command doorbell.
//!
//! Wire contract from Linux `drivers/gcip/iif/include/iif/iif-shared.h`,
//! `iif-fence-table.c`, `iif-direct.c` and `iif-fence.c`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic name.
pub const DEVICE: &str = "iif";

mod abi;
pub use abi::{
    Definition, Failure, IDS, Ip, Kind, Mask, POINTS, Point, Progress, Sample, TABLE_BYTES,
};
mod error;
pub use error::{Error, Fault, Invalid, Result, Wait};
mod tables;
pub use tables::Tables;
mod manager;
pub use manager::{Delivery, Fence, Grants, Manager, State};
mod submit;
pub use submit::{Completion, Submission};

#[cfg(kani)]
mod proofs;
