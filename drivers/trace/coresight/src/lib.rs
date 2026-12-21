//! Arm CoreSight management shared by trace sources, links and sinks.
//!
//! ## Layers
//!
//! [Component] handles the local registers. [Ids] and [Ports] track
//! the resources shared by a trace path.
//!
//! ## Who owns what
//!
//! A [`Component`] owns one register mapping. An active self-hosted
//! claim excludes other management agents.
//!
//! ## Concurrency contract
//!
//! Serialize management and routing across all local users.
//! Keep clocks on until release. [`Access`] re-locks the component even
//! when a control operation is cancelled. Claim and software lock
//! management never modify debug authorization.
//!
//! ## Lifecycle
//!
//! [`Ids`] assigns trace IDs within a shared data stream. Keep IDs
//! reserved until every downstream buffer carrying their data drains.
//! [`Ports`] tracks first and last users at each link input or output.
//!
//! ## Wiring it into a kernel
//!
//! Bind the component mappings to the trace topology. Keep one ID
//! allocator per shared stream and one set of port counts per link.
//! Program sinks and links before allowing the source to produce data.
#![no_std]
#![forbid(unsafe_code)]
mod access;
mod claim;
pub use claim::{Claim, ClaimPort};
pub mod error;
mod ids;
mod ports;
pub use ports::{PortError, Ports};
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use access::{Access, Component, checked, read, verify_claim};
pub use error::{Error, Fault, Invalid, Result};
pub use ids::{Ids, TraceId};
/// Diagnostic name.
pub const DEVICE: &str = "coresight";

/// A byte offset in a circular trace buffer, independent of the
/// physical order of the sink's DMA pages. Use positions only within
/// the capture in which they were sampled.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Position {
    /// Logical byte index of the next word.
    pub offset: usize,
    /// Usable ring size in bytes.
    pub capacity: usize,
}
