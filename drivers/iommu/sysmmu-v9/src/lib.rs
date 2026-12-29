//! # halos-sysmmu-v9
//!
//! Samsung SysMMU v9 and PCIe SysMMU.
//!
//! ## Layers
//!
//! [`wire`] describes page sizes, AP bits, VA packing and stream tables.
//! [`domain`] owns caller-provided tables. [`ctrl`] manages PMMU selection,
//! per-VM roots and invalidations. [`irq`] exposes ordinary and secure faults.
//!
//! ## Who owns what
//!
//! The platform supplies a powered register window, a shared immutable
//! blocking root, table pools and an authorized VM mask. Keep every DMA
//! buffer pinned through all detach and invalidation operations. The
//! controller stores active roots, without owning the attached domains.
//!
//! ## Concurrency contract
//!
//! Serialize updates under one owner. Stop clients before changing any
//! attachment, before suspend and throughout shutdown. The fault top
//! half reads registers. A worker rechecks and clears the record after
//! resolving it. Retire independent IRQ handles before power changes.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `identify` | sysmmu_get_hw_info |
//! | handoff / reset | `start` | __sysmmu_enable, __sysmmu_set_stream |
//! | configure | `attach`, `block` | __sysmmu_enable_vid, __sysmmu_enable_nocount |
//! | map | `Domain::map`, `Domain::unmap` | samsung_sysmmu_map, samsung_sysmmu_unmap |
//! | run | `sync`, `sync_group` | samsung_sysmmu_iotlb_sync |
//! | fault | `irq_handle`, `on_irq`, `Secure` | sysmmu_get_interrupt_info, sysmmu_clear_interrupt |
//! | recover | `suspend`, `resume`, `stop` | samsung_sysmmu_runtime_resume, __sysmmu_disable |
//!
//! ## Wiring it into a kernel
//!
//! Use [`Geometry::PCIE`] for PCIe. A [`Flush`] returned by mapping or
//! unmapping must be applied on every unit using the domain. Then call
//! [`Domain::flushed`] to recycle table pages. The [`iommu::Attach`]
//! device argument is a VID and the channel is `()`. Inherent methods
//! accept a VID mask. Detach leaves translation on with an empty root.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod domain;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Private, State, sync_group};
pub use domain::{Block, Domain, Flush, Geometry};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use irq::{Event, IrqHandle, Secure};
pub use wire::{Direction, Match, Mode, Permissions, Prefetch, Stream, Tlb};
/// Diagnostic name.
pub const DEVICE: &str = "sysmmu-v9";
