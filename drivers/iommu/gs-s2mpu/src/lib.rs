//! # halos-gs-s2mpu
//!
//! Google v9 stage-2 DMA memory protection.
//!
//! ## Layers
//!
//! [`wire`] packs protection nibbles and coarse descriptors. [`domain`]
//! owns the second-level tables. [`ctrl`] installs per-VID protection and
//! synchronizes updates. [`irq`] captures physical address faults.
//!
//! ## Who owns what
//!
//! The caller owns the powered device, the upstream StreamID to VID
//! mapping and the policy for granting physical memory. Operate at the
//! privilege level that owns these registers. Keep protection tables
//! pinned, aligned and outside device-writable memory. Every domain
//! starts with no permissions. The immutable hole remains inaccessible.
//!
//! ## Concurrency contract
//!
//! One writer per domain and unit. Only one update may be outstanding
//! per domain. Drain clients before rebinding. Do not release a protected
//! page until the flush has completed on every unit. Retire independent
//! IRQ handles before changing power or VID ownership.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `identify` | pkvm_s2mpu_register |
//! | handoff / reset | `start` | __initialize_ctx, initialize_with_prot |
//! | configure | `attach` | init_with_mpt |
//! | map | `protect` | __mpt_idmap_prepare |
//! | run | `begin`, `complete` | __mpt_idmap_apply, __mpt_idmap_complete |
//! | fault | `irq_handle`, `on_irq` | pkvm-s2mpu-faults-v9.c |
//! | recover | `suspend`, `resume`, `stop` | s2mpu_suspend, s2mpu_resume |
//!
//! ## Wiring it into a kernel
//!
//! Supply a unique domain ID and one secondary buffer for each gigabyte
//! that needs granular updates. [`iommu::Domain`] exposes identity-only
//! mapping. Apply each token through [`iommu::Invalidate`] or
//! [`sync_group`], then call [`Domain::complete`]. Use `protect` to
//! change an existing grant. Reattach after resume. A timeout requires
//! quiescing all affected masters and restoring deny-all protection.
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
pub use ctrl::{Config, Controller, Detected, Retries, State, Timeouts, sync_group};
pub use domain::{Domain, Flush};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Event, IrqHandle};
pub use wire::{Granule, Permission};
/// Diagnostic name.
pub const DEVICE: &str = "gs-s2mpu";
