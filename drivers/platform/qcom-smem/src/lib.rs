//! Qualcomm shared memory (SMEM), versions 11 and 12.
//!
//! ## Layers
//!
//! [Controller] owns the shared memory and one TCSR mutex. [layout]
//! discovers partitions, `heap` traverses and appends items, [Item]
//! describes a fixed, nonmoving payload. Clients such as GLINK and SMP2P
//! exchange data in that payload under their own ownership protocols.
//!
//! ## Who owns what
//!
//! Firmware creates the shared memory header and partitions. The caller
//! maps coherent memory and a single hardware lock register and provides
//! the local host information. A lock is reserved for SMEM across all
//! clients, including other processors. All offsets are mapping-relative.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qcom_smem_map_memory |
//! | handoff | `start` | qcom_smem_probe |
//! | configure | `allocate`, `ensure` | qcom_smem_alloc |
//! | run | `get`, `view` | qcom_smem_get |
//! | stop | `stop` | qcom_smem_remove |
//! | recover | `stop`, `start` | qcom_smem_restore |
//!
//! ## Concurrency contract
//!
//! One local owner of the lock register. Waiting for a remote owner is
//! bounded. All work between acquisition and release is synchronous.
//! Never retain items across SMEM reinitialization. Quiesce all clients
//! before relinquishing memory. The allocator follows the firmware's
//! append-only contract and never frees shared records.
//!
//! ## Wiring it into a kernel
//!
//! Map the reserved regions and supply the hardware mutex for the
//! partition table. Bind clients to the item IDs negotiated with their
//! remote processors. Keep the mappings live for the full client lifetime.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
mod heap;
pub mod item;
pub mod layout;
pub mod lock;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use item::{Item, View};
pub use layout::{Info, Target, Version};
/// Diagnostic source.
pub const DEVICE: &str = "qcom-smem";
