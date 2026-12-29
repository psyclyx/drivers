//! # halos-coresight-remote-etm
//!
//! Qualcomm remote processor trace output over QMI.
//!
//! ## Layers
//!
//! [`Controller`] tracks an instance of the CoreSight v01 service.
//! [`qmi::coresight`] encodes the ETM command. [`ipc::qmi::Channel`]
//! owns transaction matching and packet progress on a dedicated port.
//!
//! ## Who owns what
//!
//! The host supplies a service instance, discovery events and a dedicated
//! [`ipc::Packet`] connected to the bound server. Firmware controls the
//! remote processor, trace configuration, data source IDs and permission.
//! The host owns downstream links, clock votes and trace buffers.
//!
//! ## Concurrency contract
//!
//! Serialize commands per instance. Keep the server and packet endpoint
//! paired until disconnect. Use [`Controller::begin`] and
//! [`Controller::poll`] in an event loop, or wrap the command in
//! [`Controller::execute`]. The transport owns interrupt handling.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, service, bind | remote_etm_probe, service_remote_etm_new_server |
//! | start | execute with Action::Start | remote_etm_enable |
//! | configure | assign_router, assign_ids | secure_etr_assign_to_mpss, qmi_assign_remote_etm_atid |
//! | stop | execute with Action::Stop | remote_etm_disable |
//! | suspend | Action::Suspend, Action::Resume | SET_ETM off and on |
//! | recover | finish, cancel_unsent, disconnect, reset | service_remote_etm_del_server, remote_etm_remove |
//!
//! ## Wiring it into a kernel
//!
//! Arm the sink before requesting trace. Only a successful reply commits
//! a transition. Dropping a future or reaching its timeout leaves the
//! transaction pending. Resume with finish on the same endpoint. If the
//! server disappears, discard that endpoint and report its identity with
//! disconnect. Where execution is uncertain, confirm stop on reconnect
//! before starting again or release the state after a remote reset.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Action, Controller, LINUX, State, service};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use qmi::coresight::{AssignEtr, AssignIds, Owner};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-remote-etm";
