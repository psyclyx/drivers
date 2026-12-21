//! # pure-smmu-v2
//!
//! Arm SMMUv2 stage-1 DMA translation and Qualcomm v500 TBUs.
//!
//! ## Layers
//!
//! [`wire`] decodes IDs and stream matches. [`ctrl`] manages register
//! pages and performs synchronous TLB invalidation with bounded waits.
//! [`irq`] separates syndrome reads from acknowledgement. [`tbu`]
//! drives ECATS. [`iommu::arm`] supplies the shared page-table walker.
//!
//! ## Who owns what
//!
//! The caller provides the powered non-secure register window, clocks,
//! interconnect votes, table pages, StreamIDs and auxiliary policy. The
//! controller preserves firmware entries on request and tracks owned
//! slots and banks. Every addressed master must be quiesced for handoff,
//! attach, detach and shutdown. Keep table pages pinned until completion.
//!
//! ## Concurrency contract
//!
//! Serialize programming and TLB commands through one [`Controller`].
//! Split IRQ handles only read MMIO. Retire them before changing ownership.
//! Keep initiators idle across ECATS and serialize the shared TCU.
//! After cancellation of a bank update, stop before reusing DMA memory.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `identify` | arm_smmu_device_cfg_probe |
//! | handoff / reset | `start`, `release_firmware` | arm_smmu_handoff_cbs, arm_smmu_device_reset |
//! | configure | `domain`, `attach` | arm_smmu_init_context_bank, arm_smmu_write_sme |
//! | run | `invalidate`, `ecats` | arm_smmu_tlb_inv_range_s1, qsmmuv500_iova_to_phys |
//! | fault | `irq_handle`, `on_irq` | arm_smmu_context_fault |
//! | stop / recover | `detach`, `stop` | arm_smmu_write_context_bank, arm_smmu_tlb_sync_global |
//!
//! ## Wiring it into a kernel
//!
//! Use native 64-bit MMIO. Obtain a [`DomainConfig`] for a free bank
//! and supply an aligned root to [`Domain::new`]. The [`iommu::Attach`]
//! channel argument is `()` since this controller also implements
//! [`iommu::Invalidate`]. Pass each unmap's [`Flush`] to the controller,
//! await success, then return it with [`Domain::flushed`].
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod tbu;
pub mod wire;
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use iommu::arm::{Domain, DomainConfig, Flush};
pub use irq::{Event, Global, IrqHandle, Resume};
pub use tbu::{Query, Tbu};
pub use wire::{Actlr, Caps, Ids, Mapping, Policy, Route, Stream, Walk};
/// Diagnostic name.
pub const DEVICE: &str = "smmu-v2";
