//! # halos-qcom-smcinvoke
//!
//! Kernel client for the Qualcomm Trusted Execution Environment object
//! transport. Linux references are drivers/soc/qcom/smcinvoke.c and
//! drivers/tee/qcomtee/{core.c,call.c,primordial_obj.c}.
//!
//! ## Layers
//!
//! [`qtee`] validates the wire tables. [`Config`] fixes service and
//! callback signatures at attachment. [`Controller`] owns the registered
//! message buffer, tracks local and remote references and sequences
//! [`scm::qtee::Service`] calls.
//!
//! ## Who owns what
//!
//! The caller supplies an authorized kernel policy, a dedicated registered
//! physical DMA extent, and storage for the handle table. It holds any
//! exported region and its bridge registration until [`Controller::unbind`]
//! succeeds. The controller creates a kernel client environment and allows
//! calls only through handles returned by that environment.
//!
//! ## Concurrency contract
//!
//! Serialize all operations. Handle [`Event`]s on a trusted kernel worker.
//! A callback or listener suspends the original call. Keep the same SCM
//! context and buffers pinned through final completion. A lost transport
//! reply requires [`Controller::resolve`] before any further submission.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | smcinvoke_probe |
//! | Start | [`Controller::start`] | qcomtee_object_get_client_env |
//! | Open | [`Controller::open`] | qcomtee_object_get_service |
//! | Invoke | [`Controller::invoke`] | qcomtee_object_do_invoke |
//! | Serve | [`Controller::answer`], [`Controller::drive`] | process_tzcb_req |
//! | Release | [`Controller::release`] | smcinvoke_release |
//! | Stop | [`Controller::stop`] | qcomtee_object_put |
//!
//! ## Wiring it into a kernel
//!
//! Use a QTEE bridge lease with separate page-aligned inbound and outbound
//! parts. Route QSEE listener continuations through a trusted listener
//! service. Return every remote handle, wait for local releases and unbind
//! exports before closing the environment. This interface is for kernel
//! clients operating under their own authority. Do not proxy untrusted
//! requests to the kernel client environment.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-smcinvoke";
#[cfg(kani)]
mod proofs;

mod callback;
mod config;
mod ctrl;
pub mod error;
mod registry;
mod wire;
pub use config::{Config, FEATURE, Method, Received, Server, Service, Timeouts};
pub use ctrl::{Call, Controller, Event, State};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use qtee::app::Listener;
pub use registry::{Binding, Handle, References, Slot};
