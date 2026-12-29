//! HDCP 2.2 for the DisplayPort output of Qualcomm SoCs.
//!
//! ## Layers
//!
//! [`Message`] places the protocol messages in the DPCD. [`Application`]
//! is the object interface of the trusted application `hdcp2p2`.
//! [`Controller`] carries messages between that application and the sink.
//!
//! ## Who owns what
//!
//! The trusted application holds the keys, checks certificates and the
//! revocation list, and turns the link cipher on. This crate sees only
//! what goes over the AUX channel anyway. The caller loads `hdcp2p2` and
//! `hdcpsrm`, keeps both objects, lends a [`Scratch`] and withholds
//! protected content unless [`Controller::session`] returns a session.
//!
//! ## Concurrency contract
//!
//! One controller per DisplayPort output. Serialize its calls with all
//! other use of the AUX channel. A dropped future can leave the application
//! in the middle of an exchange. Call [`Controller::stop`] after it.
//! If the context changed during the dropped call, the application refuses.
//! Then unload and reload it, and attach a new controller.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | sde_dp_hdcp2p2_init |
//! | probe | [`Controller::provisioned`], [`capable`] | hdcp2_feature_supported, dp_hdcp2p2_supported |
//! | start | [`Controller::start`] | hdcp2_app_start |
//! | run | [`Controller::authenticate`], [`Controller::check`] | dp_hdcp2p2_authenticate, dp_hdcp2p2_cp_irq |
//! | stop | [`Controller::stop`] | sde_hdcp_2x_clean |
//! | recover | [`Controller::stop`], then [`Controller::start`] | HDCP_STATE_AUTH_FAIL in dp_display.c |
//!
//! ## Wiring it into a kernel
//!
//! Implement [`Application`] with the object transport, for example
//! `halos-qcom-smcinvoke`. Once video runs, start and authenticate. On a
//! DisplayPort attention message with CP_IRQ blank protected content and
//! call [`Controller::check`]. After a failure the application is released,
//! so a new attempt begins with [`Controller::start`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-hdcp";
pub mod app;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
mod sink;
pub mod wire;
pub use app::{Application, Method, Reply};
pub use ctrl::{Action, Config, Content, Controller, Output, Scratch, Session, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use sink::capable;
pub use wire::Message;
