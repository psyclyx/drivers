//! # halos-qcom-smmu-proxy
//!
//! Asks a trusted virtual machine to map lent memory for a device.
//!
//! ## Layers
//!
//! [`wire`] is the format of the messages. [`Proxy`] exchanges them over the
//! message queue between the two machines, one at a time.
//!
//! ## Who owns what
//!
//! The caller lends the memory first and passes the handle of the memory
//! parcel. From the map request until the unmap response the trusted machine
//! uses it, so do not reclaim the parcel in between. The address that comes
//! back is only good for the devices behind the named context bank.
//!
//! ## Concurrency contract
//!
//! One owner. The messages carry no number, so [`Proxy`] remembers a request
//! that nobody waits for any more and drains its response before the next.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Proxy::new`] | sender_probe_handler |
//! | Run | [`Proxy::map`], [`Proxy::unmap`], [`Proxy::switch`] | smmu_proxy_map, smmu_proxy_unmap, smmu_proxy_switch_sid |
//! | Recover | [`Proxy::settle`] | none |
//! | Stop | drop it | gh_msgq_unregister |
//!
//! ## Wiring it into a kernel
//!
//! Bind the Gunyah message queue with label [`LABEL_OFFSET`] above the
//! first Qualcomm one. Keep the system awake during a request, since the
//! other machine only runs while this one does.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-smmu-proxy";
/// Position of the queue's label among those of Qualcomm.
/// linux: GH_MSGQ_LABEL_SMMU_PROXY.
pub const LABEL_OFFSET: u32 = 9;
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Proxy, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Access, Bank, Direction, Mapping, Request};
