//! # halos-smmu-v2
//!
//! Arm SMMUv2 stage-1 DMA translation, Qualcomm v500 TBUs and QTB500s.
//!
//! ## Layers
//!
//! [`wire`] decodes IDs and stream matches. [`ctrl`] manages register
//! pages and performs synchronous TLB invalidation with bounded waits.
//! [`external`] hands the table base of a bank to another bus master.
//! [`setup`] writes the implementation defined registers of a start.
//! [`irq`] separates syndrome reads from acknowledgement. [`tbu`]
//! drives ECATS and [`qtb`] its successor in the QTB500. [`iommu::arm`] supplies the shared page-table walker.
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
//! A cancelled [`Bank`] invalidation is only still owed. An external
//! writer can switch tables at any time in between, since no command
//! reads the table base to decide anything.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `identify` | arm_smmu_device_cfg_probe |
//! | handoff / reset | `start`, `release_firmware`, `take_over`, `give_back` | arm_smmu_handoff_cbs, arm_smmu_device_reset |
//! | configure | `domain`, `attach` | arm_smmu_init_context_bank, arm_smmu_write_sme |
//! | configure | `attach_external` | qcom_adreno_smmu_alloc_context_bank, kgsl_iommu_set_pt |
//! | run | `invalidate`, `ecats`, `ecats_qtb` | arm_smmu_tlb_inv_range_s1, qsmmuv500_iova_to_phys |
//! | fault | `irq_handle`, `on_irq` | arm_smmu_context_fault |
//! | fault | `set_faults`, `terminate_stall` | kgsl_iommu_set_pf_policy, kgsl_iommu_pagefault_resume |
//! | stop / recover | `detach`, `stop` | arm_smmu_write_context_bank, arm_smmu_tlb_sync_global |
//! | recover | `power_lost`, `restart` | arm_smmu_runtime_resume, kgsl_iommu_start |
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
pub mod external;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod qtb;
pub mod regs;
pub mod setup;
pub mod tbu;
pub mod wire;
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use external::{Bank, External, Faults, Root, Stall};
pub use iommu::arm::{Domain, DomainConfig, Flush};
pub use irq::{Event, Global, IrqHandle, Resume};
pub use qtb::{Halt, Qtb, Unit};
pub use setup::{ImplDef, Setup};
pub use tbu::{Query, Tbu};
pub use wire::{Actlr, Caps, Ids, Mapping, Policy, Route, Stream, Tlbi, Walk};
/// Diagnostic name.
pub const DEVICE: &str = "smmu-v2";
