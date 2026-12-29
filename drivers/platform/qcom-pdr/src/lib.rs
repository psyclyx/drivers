//! # halos-qcom-pdr
//!
//! Qualcomm service registry clients for protection-domain discovery,
//! state observation, indication acknowledgement and restart.
//!
//! ## Layers
//!
//! [`Locator`] assembles revision-consistent lookup pages.
//! [`Notifier`] manages a listener on one remote instance.
//! [`qmi::servreg`] decodes service messages and [`ipc::qmi`] tracks
//! the primary exchange on each connected endpoint.
//!
//! ## Who owns what
//!
//! The host owns service discovery, endpoint identity, acknowledged
//! consumer shutdown and restart authorization. Provide byte arrays for
//! the locator, a caller-sized [`Domain`] cache and a notification queue.
//!
//! ## Concurrency contract
//!
//! Bind a separate packet stream to each client. Serialize operations on
//! that client. A state update invokes the local handler before its
//! acknowledgement is issued. Drop-safe continuations retain published
//! requests. A listener can acknowledge updates during an active restart.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Discover | [`Locator::start`] | init_service_locator |
//! | Resolve | [`Locator::lookup`] | service_locator_send_msg |
//! | Subscribe | [`Notifier::execute`] | service_notif_register_notifier |
//! | Handle updates | [`Notifier::step`] | root_service_service_ind_cb, send_ind_ack |
//! | Restart | [`Request::Restart`] | service_notif_pd_restart |
//! | Disconnect | [`Notifier::disconnect`] | service_notifier_del_server |
//!
//! ## Wiring it into a kernel
//!
//! Connect to [`qmi::servreg::locator::SERVICE`] and request a service.
//! Use the chosen [`Domain::instance`] when resolving
//! [`qmi::servreg::notify::SERVICE`]. Keep processing updates while the
//! domain is active. Unregister listeners before closing. On a forced
//! disconnect, drain stale packets and re-resolve stale domain records
//! before reconnecting. Linux references are service-locator.c,
//! service-notifier.c and their private headers.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pdr";
mod domain;
pub mod error;
mod locator;
mod notifier;
#[cfg(kani)]
mod proofs;
pub use domain::{Domain, Name};
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{
    Bound,
    time::{ms, us},
};
pub use locator::{Database, Discovery, Locator, Lookup, Snapshot};
pub use notifier::{Cause, Change, Event, Notifier, Outcome, Receipt, Request, Root};
pub use qmi::servreg::notify::State as ServiceState;
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Resources checked.
    Attached,
    /// Connected service endpoint.
    Online,
    /// Transport or service state uncertain.
    Failed,
    /// No active listener or lookup.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Online => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Service deadlines.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Complete lookup or registry operation.
    pub lookup: Bound,
    /// Listener exchange, including indication acknowledgements.
    pub notify: Bound,
}

impl Timeouts {
    /// Linux QMI_SERVREG_LOC_SERVER_TIMEOUT and SERVER_TIMEOUT.
    pub const LINUX: Self = Self {
        lookup: Bound::new(ms(2000), us(100)),
        notify: Bound::new(ms(500), us(100)),
    };
    /// Linux 6.12 with the firmware of SM8850: five seconds for each.
    /// linux: pdr_get_domain_list, pdr_register_listener and pdr_restart_pd
    pub const SM8850: Self = Self {
        lookup: Bound::new(ms(5000), us(100)),
        notify: Bound::new(ms(5000), us(100)),
    };
}
