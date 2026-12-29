//! # halos-qcom-memshare
//!
//! Qualcomm dynamic heap sharing service. Grant physically contiguous
//! buffers to authorized remote clients, answer size queries and reclaim
//! or retain regions across processor resets.
//!
//! ## Layers
//!
//! [`Controller`] serves [`qmi::memshare`] requests over an
//! [`ipc::Datagram`] endpoint. [`scm::memory`] changes VM ownership.
//! [`Pool`] supplies DMA buffers with physical bus addresses.
//!
//! ## Who owns what
//!
//! The host sets client, peer and VM identities, authorizes requests,
//! provides a pool and secure channel, registers the service, quiesces
//! remote access and guarantees storage lifetime. A [`Client`] owns its
//! buffer until a confirmed handback to the host. Descriptors, padding
//! and optional guard pages are excluded from visible payload bytes.
//!
//! ## Concurrency contract
//!
//! Serialize operations on a server, including subsystem notifications.
//! Retain the same transport, allocator, clients and assignment scratch
//! while a transaction is pending. A dropped future resumes without
//! repeating an accepted assignment. A failed secure transport requires
//! external ownership confirmation through [`Controller::resolve`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | memshare_probe |
//! | Prepare permanent buffers | [`Controller::start`] | memshare_child_probe |
//! | Serve clients | [`Controller::service`] | handle_alloc_generic_req, handle_free_generic_req, handle_query_size_req |
//! | Reset | [`Controller::before_shutdown`], [`Controller::after_powerup`] | modem_notifier_cb |
//! | Reclaim | [`Controller::stop`] | memshare_remove |
//!
//! ## Wiring it into a kernel
//!
//! Use a QRTR server for [`qmi::memshare::SERVICE`], [`qmi::memshare::VERSION`] and
//! [`qmi::memshare::INSTANCE`]. Bind each client to its authenticated remote
//! address. Dispatch a command from the receive worker, then let the
//! controller return its reply to that same peer. Invalidate stale
//! packets before rebinding after a restart. Quiesce all remote clients
//! before stopping. Never drop a pool, client table or descriptor buffer
//! while firmware or a remote VM can access it. Linux reference
//! drivers/soc/qcom/memshare/msm_memshare.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-memshare";
mod control;
pub mod error;
mod heap;
#[cfg(kani)]
mod proofs;
mod server;
pub use control::Controller;
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use heap::{Client, Fixed, Lease, Pool, Reservation};
use hw::{
    Bound,
    time::{ms, us},
};
pub use qmi::memshare::{Block, Key, Processor};
pub use server::{Event, Outcome};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Storage validated.
    Attached,
    /// Allocating early reservations.
    Preparing,
    /// Listening for requests.
    Online,
    /// Reclaiming allocations.
    Stopping,
    /// VM assignment outcome unknown.
    Failed,
    /// All regions returned to the host.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Preparing => Configured,
        Online => Running,
        Stopping => Configured,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Reservation lifetime.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Policy {
    /// Allocate at startup, retain across frees and restarts.
    Boot,
    /// Allocate on demand, retain across frees and restarts.
    Retain,
    /// Allocate on demand, reclaim on free or when unused after restart.
    Dynamic,
}

/// Host-authorized remote client.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Profile<A> {
    /// Trusted endpoint address.
    pub peer: A,
    /// Client and processor identity.
    pub key: Key,
    /// Remote VM granted read and write access.
    pub vmid: u8,
    /// Capacity in bytes, zero for a query-only client.
    pub maximum: u32,
    /// Allocation and retention policy.
    pub policy: Policy,
    /// Reserve an additional ungranted page after the payload.
    pub guard: bool,
}

/// Memory and reply constraints.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// VM assignment granule in bytes, power of two at least four KiB.
    pub page: usize,
    /// Bound on each reply publication.
    pub reply: Bound,
}

impl Config {
    /// Four KiB guard granule with a finite host-side send timeout.
    pub const LINUX: Self = Self {
        page: 4096,
        reply: Bound::new(ms(100), us(100)),
    };
}
/// Exclusive ownership.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Owner {
    /// Memory accessible by the host.
    Host,
    /// Memory assigned to the configured VM, and to the host as well for a
    /// shared client.
    Remote,
}

/// Ownership change awaiting independent confirmation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Uncertain {
    /// Client table index.
    pub index: usize,
    /// Intended new owner.
    pub target: Owner,
    /// Server state to resume.
    pub phase: State,
}

/// Bytes required for a single-region VM assignment, aligned to 64.
pub const SCRATCH: usize = 192;
