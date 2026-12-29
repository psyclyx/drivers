//! # halos-iommu
//!
//! The IOMMU core every IOMMU driver in this workspace implements: the
//! contracts an embedder's DMA layer programs against, lifted from what
//! `halos-smmu-v3` and `halos-intel-iommu` share. The vocabulary is Linux
//! `include/linux/iommu.h` (`IOMMU_READ`.., `pgsize_bitmap`, the aperture,
//! `iommu_domain_ops::map_pages`/`unmap_pages`/`iotlb_sync`/`iova_to_phys`,
//! `iommu_ops::attach_dev`, `report_iommu_fault()`); the IOMMU core itself
//! (groups, default domains, the DMA API, IOVA allocation) is not here: it
//! is the embedder's.
//!
//! ## Layers
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`arm`] | Arm SMMUv2 and SMMUv3 stage-1 page tables and flush records |
//! | [`prot`] | [`Prot`]: what a mapping allows (`IOMMU_*`) |
//! | [`domain`] | [`Domain`]: map / unmap returning what must be invalidated, `flushed`, `iova_to_phys`; [`PageSizes`] (`pgsize_bitmap`, `iommu_pgsize()`) |
//! | [`inv`] | [`Invalidate`] (`async` apply a flush) and [`InvalidationQueue`] (sync `submit` → ticket, `poll`) |
//! | [`lease`] | Ordered ownership of fixed DMA ranges across cancellation and rollback |
//! | [`attach`] | [`Attach`]: point a device at a domain, or block it |
//! | [`fault`] | [`Fault`]: a translation fault as plain data |
//!
//! ## Who owns what
//!
//! The embedder decides which context holds each value. A domain
//! value owns its page tables (its owner maps and unmaps, sync, never
//! touching a register); the invalidation channel owns its ring; the table
//! that says which domain a device uses (an SMMU stream table, a VT-d root
//! table) is the attach side. The three meet only through values passed by
//! the caller: a domain's [`Domain::Flush`] goes to whoever owns the
//! channel, and the channel says when it has completed.
//!
//! ## Concurrency contract
//!
//! No lock, atomic or interior mutability; every mutation takes `&mut
//! self`. The one ordering rule the contract adds: a page-table change is
//! not visible to the IOMMU, and pages it unlinked may not be reused, until
//! its flush has been applied and the domain told so with
//! [`Domain::flushed`].
//!
//! ## Waiting
//!
//! [`Domain`] methods and [`InvalidationQueue::submit`]/[`poll`](InvalidationQueue::poll)
//! never wait. [`Invalidate::invalidate`] and the [`Attach`] methods are
//! `async` over the caller's [`Hal`](hw::Hal) (they wait for the IOMMU
//! and publish memory), bounded by the driver's own `Timeouts`.
//!
//! ## Lifecycle
//!
//! The core has no device; bring-up, enable, disable and recovery are the
//! drivers' (their Lifecycle tables). Through this crate:
//!
//! | Stage | Here |
//! |-------|------|
//! | attach / handoff / reset | the driver's `Controller` |
//! | configure | [`Attach::attach_device`], [`Domain::map`] |
//! | start / stop | the driver's |
//! | recover | the driver's; [`Attach::detach_device`] isolates a device |
//!
//! ## Wiring it into a kernel
//!
//! ```text
//! bring the unit up with its driver; build a domain and the channel
//! table.attach_device(hal, &mut chan, dev, &dom).await?          // iommu_attach_device()
//! dma_map:   if let Some(f) = dom.map(hal, iova, pa, len, Prot::READ | Prot::WRITE)? {
//!                chan.invalidate(hal, &f).await?; dom.flushed(f)   // iotlb_sync_map (VT-d caching mode)
//!            }
//! dma_unmap: let f = dom.unmap(iova, len)?;
//!            chan.invalidate(hal, &f).await?; dom.flushed(f)       // iotlb_sync: only now reuse the IOVA
//!   or, without waiting: t = chan.submit(hal, &f)?; ... chan.poll(hal, t) is Ready → dom.flushed(f)
//! fault:     iommu::Fault::from(driver_record)                     // report_iommu_fault()
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// This crate's name: what `log!` lines and `hw` events from it would be
/// tagged with (it emits none).
pub const DEVICE: &str = "iommu";

#[cfg(test)]
extern crate std;

pub mod arm;
pub mod attach;
pub mod domain;
pub mod fault;
pub mod inv;
pub mod lease;
pub mod prot;

#[cfg(kani)]
mod proofs;

pub use attach::Attach;
pub use domain::{Domain, PageSizes};
pub use fault::{Access, Fault, Reason};
pub use inv::{Invalidate, InvalidationQueue};
pub use prot::Prot;
