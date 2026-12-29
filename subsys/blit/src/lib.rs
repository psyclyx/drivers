//! # halos-blit
//!
//! Plane layout and DMA ownership shared by image processing engines.
//!
//! ## Layers
//!
//! [`image`] describes buffer locations, crops and plane layouts.
//! [`queue`] tracks access by independent hardware jobs. The driver
//! implements [`Engine`] and derives layouts from its pixel formats.
//!
//! ## Who owns what
//!
//! [`Pool`] owns the caller-supplied DMA buffers. [`Client`] can inspect
//! mappings and access idle storage. A driver stages its whole command
//! with [`Plan`], publishes before submission and retires completed slots.
//!
//! ## Concurrency contract
//!
//! Serialize all calls. Multiple jobs may read one mapping. Writeback
//! requires exclusive ownership, even for a partial destination. Register
//! and IOMMU state stay with the device-specific driver and embedding.
//!
//! ## Lifecycle
//!
//! Fill inputs through [`Client::write`], then resolve the job inputs
//! and outputs using [`Pool::plan`]. [`Plan::publish`] performs cache
//! maintenance, marks leases active and issues a DMA write fence.
//! [`Pool::complete`] or [`Pool::reset`] returns those leases to the CPU.
//!
//! ## Wiring it into a kernel
//!
//! Supply disjoint, physically nonaliasing mappings with no cache lines
//! shared across buffers. Keep them pinned through device reset or
//! completion. Pass the engine's inclusive address limit to [`Pool::new`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "blit";
pub mod image;
#[cfg(kani)]
mod proofs;
pub mod queue;
pub use fb::Rect;
pub use image::{Address, Image, Layout, Planes, Storage};
pub use queue::{Access, Client, Engine, Plan, Pool, Ticket};
/// Invalid image description, mapping or ownership.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// Empty, out-of-bounds or improperly sampled image.
    Geometry,
    /// Malformed plane description.
    Layout,
    /// Unknown buffer or slot.
    Index,
    /// DMA address, length or alignment is invalid.
    Mapping,
    /// CPU access to a device-only buffer, a protected binding through
    /// an ordinary path or mixed protection within one image.
    Protection,
    /// Mappings or planes overlap, or a job reads its own destination.
    Overlap,
    /// Pool or hardware queue size outside supported limits.
    Capacity,
    /// A hardware job owns the requested slot or buffer.
    Busy,
    /// A different job owns this slot or the ticket has already retired.
    Stale,
    /// The monotonic issue sequence cannot advance.
    Exhausted,
}
/// Image or ownership operation result.
pub type Result<T> = core::result::Result<T, Error>;
