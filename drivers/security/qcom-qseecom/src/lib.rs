//! # halos-qcom-qseecom
//!
//! QSEE kernel application management and listener continuations. Linux
//! references are drivers/misc/qseecom.c and drivers/firmware/qcom/qcom_scm.c.
//!
//! ## Layers
//!
//! [`qtee::app`] validates names, response registers and wire layout.
//! [`Controller`] holds the authorized application and listener tables,
//! prepares registered DMA and drives [`scm::Scm`] through
//! [`scm::qtee::Service`].
//!
//! ## Who owns what
//!
//! The kernel supplies a dedicated physically contiguous workspace and
//! the exact application names, methods and permitted listeners. It owns
//! power votes, bridge registration, authorization and any approved signed
//! images. The monitor authenticates applications. No command or image
//! authority may be delegated to untrusted callers.
//!
//! ## Concurrency contract
//!
//! Serialize all QSEE traffic, including listener continuations. Keep
//! the transport, images, registrations and workspace pinned until the
//! original result or a confirmed reset. A dropped monitor future or
//! uncertain transport result requires [`Controller::resolve`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qseecom_probe |
//! | Start | [`Controller::start`] | qseecom_init_control |
//! | Register | [`Controller::register`] | qseecom_register_listener |
//! | Open | [`Controller::open`] | qseecom_start_app |
//! | Send | [`Controller::send`] | qseecom_send_command |
//! | Listen | [`Controller::answer`], [`Controller::resume`] | __qseecom_process_incomplete_cmd |
//! | Close | [`Controller::close`] | qseecom_shutdown_app |
//! | Deregister | [`Controller::deregister`] | __qseecom_unregister_listener |
//! | Stop | [`Controller::stop`] | qseecom_remove |
//!
//! ## Wiring it into a kernel
//!
//! Use one registered QTEE bridge lease. Reserve the command pair, two
//! cache lines for the separate empty grant tables and a dedicated
//! aligned buffer for each listener. Supply approved methods with
//! [`Application::new`]. After [`Event::Ready`], register listener services
//! before opening applications. Route SMCINVOKE listener handoffs through
//! [`Controller::from_object`] and return [`Event::Object`] to the suspended
//! object client. Close all references, deregister listeners and stop
//! before releasing the lease.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qseecom";
mod config;
mod ctrl;
pub mod error;
mod monitor;
#[cfg(kani)]
mod proofs;
mod service;
mod workspace;
pub use config::{
    Application, Config, Handle, ListenerMode, Method, Ownership, Profile, Server, SignedImage,
    Timeouts,
};
pub use ctrl::{Controller, Event, State};
pub use error::{Error, Fault, Invalid, Result, Wait};
