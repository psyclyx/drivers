//! # halos-qcom-modem
//!
//! Integrated Qualcomm modem control over QRTR. Each controller uses
//! one service endpoint and retains its own transactions, indications and
//! resource state. Packet data sessions and positioning use separate clients.
//!
//! ## Layers
//!
//! [`Controller`] dispatches serialized [`Command`]s and typed service
//! events over [`ipc::Packet`]. Each [`Device`] owns one service's local
//! state. [`qmi`] provides wire definitions and nested field access.
//!
//! ## Who owns what
//!
//! The embedding discovers and authorizes the peer, supplies packet
//! storage, clocks and notification callbacks, and retains all subscriber,
//! network, card, user and carrier policy. Service calls can have external
//! effects, including transmission and persistent changes. No actions are
//! taken on behalf of a caller who only receives indications. Treat all
//! modem traffic, including metadata, as private.
//!
//! ## Concurrency contract
//!
//! Serialize each client. Independent services, subscriptions and ports
//! can run concurrently. A timeout or cancelled future preserves the
//! request for [`Controller::finish`]. A published request is never resent.
//! A service can deliver asynchronous data before acknowledging the command.
//! Dispatch notices during commands and while idle. Never hold a callback
//! reference or replace a port across a live transaction.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Discover | [`address`] | QRTR_NEW_SERVER |
//! | Attach | [`Controller::new`] | qmi_client_new |
//! | Submit | [`Controller::begin`] | qmi_client_send |
//! | Service | [`Controller::step`] | qmi_device_process_message |
//! | Complete | [`Controller::complete`] | qmi_client_*_finish |
//! | Drain | [`Controller::drain`] | QMI service indications |
//! | Detach | [`Controller::stop`] | qmi_device_release_client |
//! | Recover | [`Controller::lost`], [`Controller::rebind`] | QRTR_DEL_SERVER |
//!
//! ## Wiring it into a kernel
//!
//! Bind an endpoint to the requested service version and instance.
//! Supply buffers sized for the largest expected reply and notification.
//! Use [`Controller::execute`] for bounded transactions. Preserve negative
//! replies for service-specific status. Clear packet buffers after consuming
//! private data. Recreate bindings and subscriptions after a subsystem
//! restart. See libqmi's service data and qmicli, and the Gobi connection
//! management wire definitions.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-modem";
#[cfg(kani)]
mod proofs;
macro_rules! merge {
    ($dst:expr, $source:expr; $($member:ident),+ $(,)?) => {{
        let dst = &mut $dst;
        let src = &$source;
        $(if src.$member.is_some() { dst.$member = src.$member; })+
    }}
}

mod bits;
pub mod calls;
pub mod cards;
pub mod configs;
mod controller;
pub mod error;
pub mod ims;
pub mod management;
pub mod messages;
pub mod network;
mod pending;
pub mod phonebook;

pub use calls::Calls;
pub use cards::Cards;
pub use configs::Configs;
pub use controller::{Command, Controller, Device, Endpoint, accepted, address};
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{Bound, time::ms};
pub use ims::{Contexts, Ims, Presence, Registration};
pub use ipc::qmi::Step;
pub use management::Management;
pub use messages::Messages;
pub use network::Network;
pub use pending::{Key, Outcome};
pub use phonebook::Phonebook;
pub use qmi::radio::Reply;

/// Pacing and time limits for serialized transactions.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Ordinary requests, auxiliary commands and short service events.
    pub control: Bound,
    /// Complete network scans and incremental scan results.
    pub scan: Bound,
}

impl Timeouts {
    /// qmicli command and network scan deadlines with a one millisecond polling interval.
    pub const LINUX: Self = Self {
        control: Bound::new(ms(10_000), ms(1)),
        scan: Bound::new(ms(300_000), ms(1)),
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// A service port has been supplied.
    Attached,
    /// The endpoint can accept operations.
    Ready,
    /// A follow-up operation, acknowledgement or explicit release remains.
    Active,
    /// A published command received an inconsistent result.
    Uncertain,
    /// Service connection lost.
    Failed,
    /// Detached and packet storage cleared.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Ready => Configured,
        Active => Running,
        Uncertain => Failed,
        Failed => Failed,
        Stopped => Stopped,
    }
}
