//! # halos-qtee-shmbridge
//!
//! QTEE shared-memory bridge registration, page allocation and cache
//! maintenance. Linux reference: drivers/firmware/qtee_shmbridge.c.
//!
//! ## Layers
//!
//! [`scm::bridge`] encodes the MP service requests. [`Controller`]
//! owns bridge handles and [`Lease`]s. Clients use [`hw::dma::View`]
//! for scoped access to a contiguous part of the shared pool.
//!
//! ## Who owns what
//!
//! The caller supplies a dedicated contiguous DMA pool with a physical
//! bus address, fixed allocation and mapping tables, and a live SCM
//! transport. It keeps external regions mapped, authorized and quiescent
//! until the corresponding deletion completes. The controller scrubs
//! the pool before publication, on release and on reset.
//!
//! ## Concurrency contract
//!
//! Serialize control operations. Each lease has an independent lifetime.
//! A client must finish all remote accesses before freeing its lease.
//! An unresolved call blocks further operations until
//! [`Controller::resolve`] or a confirmed secure-domain reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qtee_shmbridge_init |
//! | Start | [`Controller::start`] | qtee_shmbridge_enable |
//! | Register | [`Controller::register`], [`Controller::query`] | qtee_shmbridge_register, qtee_shmbridge_query |
//! | Allocate | [`Controller::allocate`], [`Controller::view`] | qtee_shmbridge_allocate_shm |
//! | Synchronize | [`Controller::flush`], [`Controller::invalidate`] | qtee_shmbridge_flush_shm_buf, qtee_shmbridge_inv_shm_buf |
//! | Free | [`Controller::free`], [`Controller::deregister`] | qtee_shmbridge_free_shm, qtee_shmbridge_deregister |
//! | Stop | [`Controller::stop`] | qtee_shmbridge_remove |
//!
//! ## Wiring it into a kernel
//!
//! Use a physically contiguous mapping aligned to [`Config::page`].
//! Enable and register the pool before exposing it to kernel clients.
//! Ensure their command buffers fit the rounded lease and retain all
//! command storage across continuations. Only trusted callers may choose
//! external VM permissions. The monitor controls each grant.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qtee-shmbridge";
#[cfg(kani)]
mod proofs;

mod ctrl;
pub mod error;
mod pool;
pub use ctrl::{Controller, Entry, Mapping, Operation, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use pool::{Lease, Slot};
/// Non-secure owner of the default communication pool.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// Explicit HLOS VM.
    Host,
    /// Hypervisor self-owner flags.
    Hypervisor,
    /// Self-owner flags only on a bridge that names no VM, such as the
    /// default pool. linux: qcom_tzmem_shm_bridge_create_with_vmid.
    Unlisted,
}

/// Shared-memory pool allocation policy.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Non-secure access profile for the default bridge.
    pub owner: Owner,
    /// Allocation granule, a power of two of at least 4096 bytes.
    pub page: usize,
}

impl Config {
    /// Linux host bridge with 4-KiB pages.
    pub const LINUX: Self = Self {
        owner: Owner::Host,
        page: 4096,
    };
    /// SM8850. linux: drivers/firmware/qcom/qcom_tzmem.c.
    pub const SM8850: Self = Self {
        owner: Owner::Unlisted,
        page: 4096,
    };
}
