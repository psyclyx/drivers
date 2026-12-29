//! # halos-gs-secure-buffer
//!
//! Secure device virtual addresses and Trusty lending for Samsung DMA heaps.
//!
//! ## Layers
//!
//! [wire] validates heap geometry and packs the firmware tag.
//! [Controller] tracks active ranges and talks to [trusty::Trusty].
//!
//! ## Who owns what
//!
//! The platform provides physically addressed, pinned pages and a single
//! secure IOVA pool. The driver holds the pages from reservation through
//! release. Callers own the endpoint, video policy and device power.
//!
//! ## Concurrency contract
//!
//! Serialize the pool and use the same Trusty endpoint for all its grants.
//! Move the opaque [Lease] to a consumer with the returned DMA window.
//! Drain the consumer and retrieve the lease before reclaiming pages.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | samsung_secure_iova_init |
//! | configure | reserve | chunk_heap_allocate, secure_iova_alloc |
//! | start | lend | buffer_protect_trusty |
//! | run | window | dma_get_iovm_map |
//! | stop | reclaim, release | samsung_dma_buffer_unprotect |
//! | recover | after_reset | platform-confirmed revocation |
//!
//! ## Wiring it into a kernel
//!
//! Plan each allocation with [Config::layout]. Back it with one physical
//! buffer per chunk and scratch for the scatterlist. Reserve any fixed
//! firmware window first. Static pages require a successful lend before
//! use. Dynamic heaps reserve a window for a separate mapping owner.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Backing, Controller, Lease, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use wire::{Config, Kind, Layout, Placement};
/// Diagnostic name.
pub const DEVICE: &str = "gs-secure-buffer";
