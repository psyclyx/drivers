//! # halos-qcom-icc-rpmh
//!
//! Interconnect of SM8850: bandwidth requests on paths become votes for the
//! bus clock managers, sent through RPMh or through a hardware arbiter.
//!
//! ## Layers
//!
//! [`canoe`] is the fabric: nodes, links, managers and QoS settings.
//! [`topology`] finds paths in it and [`vote`] turns requests into votes.
//! [`Direct`] sends them over any [`rpmh::Rpmh`], [`Arbitrated`] over any
//! [`rpmh::crm::Crm`]. Their ports implement [`interconnect::Path`].
//!
//! ## Who owns what
//!
//! One controller per voter. The caller lends the endpoint. The nodes of
//! different voters are disjoint, so controllers never share a path. Only
//! [`Direct`] for the application processors touches the QoS registers.
//!
//! ## Concurrency contract
//!
//! One writer per controller. A failed or cancelled request may have taken
//! effect in part. The controller then refuses requests until `restore`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Direct::new`], [`Arbitrated::new`] | |
//! | configure | [`Direct::start`], [`Direct::bind`] | qcom_icc_rpmh_probe, of_icc_get |
//! | QoS | [`Direct::hold`], [`qos::apply`] | qcom_icc_rpmh_configure_qos |
//! | run | [`Direct::set`], [`Direct::sync`] | icc_set_bw, icc_sync_state |
//! | recover | [`Direct::restore`] | |
//! | stop | release every slot | icc_put |
//!
//! ## Wiring it into a kernel
//!
//! Start after the RSC and before the first DMA master. Let every driver
//! bind its paths by the node numbers of the device tree and request what it
//! needs, then call [`Direct::sync`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
pub mod arbitrated;
pub mod canoe;
pub mod direct;
pub mod error;
pub mod id;
#[cfg(kani)]
mod proofs;
pub mod qos;
mod table;
pub mod topology;
pub mod vote;
pub use arbitrated::{Arbiter, Arbitrated};
pub use direct::{Direct, Voter};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use topology::Noc;
pub use vote::Scope;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-icc-rpmh";

/// Controller lifecycle.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State {
    /// Addresses unknown.
    New,
    /// Accepting requests.
    Running,
    /// Votes are on their way. Left behind by a cancelled request.
    Changing,
    /// A vote failed. Restore before the next request.
    Failed,
}
hw::staged! {
    State {
        New => Attached,
        Running => Running,
        Changing => Configured,
        Failed => Failed,
    }
}
