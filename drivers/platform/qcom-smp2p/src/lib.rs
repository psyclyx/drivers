//! Qualcomm shared-memory point-to-point signaling (SMP2P).
//!
//! ## Layers
//!
//! [wire] reads and publishes the v1 entry table. [edges] tracks
//! bit changes per subscribed name. [Controller] negotiates features,
//! dispatches updates and acknowledges subsystem restarts. Linux
//! reference: drivers/soc/qcom/smp2p.c. [sleep] handles the separate
//! AP suspend notifier and remote wake hold over shared signal words.
//! [smq] carries opaque, block-framed messages using a dedicated entry.
//!
//! ## Who owns what
//!
//! The caller owns SMEM and IPCC. Supply the two item IDs, processor
//! IDs, outgoing names, subscriptions and an IPCC doorbell. The
//! controller owns the outbound item contents and subscription history.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `watch` | qcom_smp2p_probe |
//! | configure | `start` | qcom_smp2p_alloc_outbound_item |
//! | handoff | `poll`, `connect` | qcom_smp2p_negotiate |
//! | run | `update`, `on_irq`, `take` | smp2p_update_bits, qcom_smp2p_notify_in |
//! | stop | `stop` | qcom_smp2p_remove |
//! | recover | `stop`, `start` | qcom_smp2p_restore |
//!
//! ## Concurrency contract
//!
//! The IPCC IRQ handle claims one route, then the caller invokes
//! `on_irq` on the owner with the SMEM mapping. During processor startup
//! use `poll` to discover a late peer item. Only these control operations
//! need the SMEM mutex. Quiesce the endpoint during SMEM reset.
//!
//! ## Wiring it into a kernel
//!
//! Subscribe to the remote names and signal bits before enabling their
//! IPCC route. Forward edge changes to the corresponding local interrupt
//! or restart consumers. Rebuild subscriptions after a shared-memory reset.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod edges;
pub mod error;
pub mod power;
#[cfg(kani)]
mod proofs;
pub mod sleep;
pub mod smq;
pub mod wire;
pub use ctrl::{Config, Controller, Port, State, Timeouts, Update};
pub use edges::{Edges, Event};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use power::{Power, PowerState};
pub use wire::{Entry, Name, Snapshot};
/// Diagnostic source.
pub const DEVICE: &str = "qcom-smp2p";
