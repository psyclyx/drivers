//! # halos-qcom-scm
//!
//! Secure Channel Manager transport for Qualcomm Arm firmware.
//!
//! ## Layers
//!
//! [`wire`] builds SMCCC register frames and the optional extended
//! argument list. [`Controller`] discovers the calling convention and
//! runs the firmware continuation and busy-retry protocols. It implements
//! [`scm::Scm`] for service clients.
//!
//! ## Who owns what
//!
//! The caller supplies an [`smccc::Monitor`] conduit and an aligned
//! firmware-accessible DMA buffer. Client drivers own buffers named
//! in service arguments. The transport never reads their contents.
//!
//! ## Concurrency contract
//!
//! One controller serializes calls. Preserve CPU affinity for interrupted
//! calls and a6 on every exception return. Busy retry is the only suspension
//! point. If firmware repeatedly interrupts one request, the controller
//! retains the continuation. Resume it with [`Controller::resume`] before
//! issuing another call or releasing memory.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qcom_scm_probe |
//! | handoff | `start` | __query_convention |
//! | run | `try_call`, `call` | qcom_scm_call_smccc |
//! | recover | `resume` | __qcom_scm_call_do_quirk |
//! | stop | `stop`, `into_buffers` | release extended argument area |
//!
//! ## Wiring it into a kernel
//!
//! Hold the required parent clocks across service use. Supply
//! [`wire::EXT_BYTES`] bytes for calls with more than four arguments.
//! A direct-only caller can supply an empty buffer. Use a physical
//! address valid for secure firmware, with a QTEE bridge if required.
//! The monitor must return a6 as well as a0 through a3.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-scm";
