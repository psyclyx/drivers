//! Samsung DisplayPort authentication using the Trusty HDCP service.
//!
//! ## Layers
//!
//! [`wire`] describes `teeif.h`. [`Controller`] serializes AUX and the
//! connected service. [`Config`] selects protocol policy and bounded
//! timing. Authentication, revocation checks, randomness, credentials,
//! session establishment and the cipher itself belong to secure firmware.
//!
//! ## Who owns what
//!
//! The caller supplies one `ipc::Packet` connection to [`PORT`], a
//! [`Scratch`] and a trained `dp_aux::Aux` link. It gates all protected
//! content. Keep it blank until [`Controller::session`] returns a current
//! session. Blank it before any IRQ, retraining, cancellation or teardown
//! and whenever either transport is unreliable. Never access the same
//! cipher through direct register controls while firmware owns it.
//!
//! ## Concurrency contract
//!
//! Serialize all operations on the channel and sink. A dropped handshake
//! can leave both partway through a transaction. Keep the channel alive
//! and call [`Controller::disconnect`] to drain the response and revoke
//! encryption. After a poisoned channel quiesce that endpoint and use
//! [`Controller::recover`] on a fresh trusted connection.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates timings without I/O |
//! | handoff | [`Controller::connect`] after link training and scanout setup |
//! | start | [`Controller::authenticate`] on content demand or firmware IRQ |
//! | service | [`Controller::check`] on CP_IRQ and link checks |
//! | stop | [`Controller::disconnect`] before releasing LINK or Trusty |
//! | recover | retry disconnect or isolate, rebind and reconcile |
//!
//! ## Wiring it into a kernel
//!
//! Defer the firmware IRQ to the serialized authentication worker.
//! For a DisplayPort service IRQ with CP_IRQ set, withhold protected
//! pixels and call [`Controller::check`]. Notify the content owner of
//! changes in [`Controller::session`]. Reset the per-connection attempt
//! budget with [`Controller::unplug`] on physical removal.
#![no_std]
#![forbid(unsafe_code)]
mod channel;
mod config;
mod ctrl;
pub mod error;
mod legacy;
mod modern;
#[cfg(kani)]
mod proofs;
mod sink;
pub mod wire;
pub use channel::Scratch;
pub use config::{Config, Policy, Retries, Timeouts};
pub use ctrl::{Action, Controller, Session, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Name used in diagnostics.
pub const DEVICE: &str = "exynos-hdcp";
/// Trusty port name, without a terminating NUL. linux: teeif.c.
pub const PORT: &str = "com.android.trusty.hdcp.auth";
