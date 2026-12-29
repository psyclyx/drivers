//! # halos-qcom-loc
//!
//! Qualcomm location service v2 over one connected QMI endpoint.
//!
//! ## Layers
//!
//! [`Controller`] combines immediate acknowledgements and deferred
//! service completions. [`Device`] tracks subscriptions, the active fix,
//! batch storage, distance request and orbit transfer. [`Event`] borrows
//! the receive packet during dispatch. [`qmi::loc`] supplies the wire
//! schemas, including raw observations. [`Fix`] converts positions without
//! using the floating-point unit.
//!
//! ## Who owns what
//!
//! The embedding discovers a QRTR endpoint, owns three byte buffers and
//! selects all positioning and event policies. It supplies the clock,
//! assistance bytes, network connections and user decisions. It records
//! any geofence IDs it creates, including their deletion before teardown.
//! No network or verification requests are acted on implicitly. Treat the
//! endpoint and every returned field as private.
//!
//! ## Concurrency contract
//!
//! One serialized client per service endpoint. Service acknowledgements
//! and indications may arrive in either order. Never replace a published
//! transaction on timeout. Resume it with [`Controller::finish`]. Use a
//! fresh port after a peer restart. Multiple independent sessions require
//! separate clients. No background waits, allocation or locks.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | QMI_LOC_REG_EVENTS |
//! | Subscribe | [`Controller::execute`] | QMI_LOC_REG_EVENTS |
//! | Configure | [`qmi::loc::SetMode`] | QMI_LOC_SET_OPERATION_MODE |
//! | Acquire | [`qmi::loc::Start`] | QMI_LOC_START |
//! | Receive | [`Controller::step`] | QMI_LOC_EVENT_POSITION_REPORT |
//! | Provide assistance | [`Controller::upload`] | QMI_LOC_INJECT_PREDICTED_ORBITS_DATA |
//! | Release | [`qmi::loc::Stop`], [`Controller::stop`] | QMI_LOC_STOP |
//! | Recover | [`Controller::lost`], [`Controller::rebind`] | QRTR_DEL_SERVER |
//!
//! ## Wiring it into a kernel
//!
//! Resolve [`address`] and supply an [`ipc::Packet`] connected to
//! that peer. Register only the events the client is permitted to consume.
//! Select a unique session number and explicitly choose whether the engine
//! can share fixes with other clients. Drain indications while idle.
//! See the public location_service_v02.h, LocApiV02.cpp and
//! loc_api_sync_req.h definitions.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-loc";
mod command;
mod controller;
mod device;
pub mod error;
mod event;
mod fix;
mod orbit;
#[cfg(kani)]
mod proofs;
pub use command::Command;
pub use controller::{Controller, Step};
pub use device::{Batch, Device, Session};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use event::Event;
pub use fix::{Coordinates, Fix, Sentence};
use hw::{Bound, time::ms};
pub use orbit::{Assistance, Progress, Upload};
use qmi::loc;

/// Discovery key for a LOC v2 instance.
pub const fn address(instance: u32) -> Option<qrtr::Service> {
    qrtr::Service::qmi(loc::SERVICE, loc::VERSION, instance)
}
/// Exchange deadline, covering acceptance and any subsequent completion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timeouts {
    /// Maximum time to spend in one finish call.
    pub exchange: Bound,
}
impl Timeouts {
    /// loc_api_sync_req.h uses a one-second deadline. Poll at one millisecond.
    pub const LINUX: Self = Self {
        exchange: Bound::new(ms(1_000), ms(1)),
    };
}
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// A connected endpoint without active subscriptions.
    Attached,
    /// Acknowledged event subscription.
    Registered,
    /// Active fix, batch or distance operation.
    Running,
    /// Command effects need external reconciliation.
    Uncertain,
    /// Peer lost.
    Failed,
    /// Host detached.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Registered => Configured,
        Running => Running,
        Uncertain => Failed,
        Failed => Failed,
        Stopped => Stopped,
    }
}
