//! # halos-google-gsa
//!
//! Google security processor command transport. Handles authenticated
//! firmware load requests and the GSC mailbox proxy. Image authentication
//! and access control remain with the security processor and platform.
//!
//! ## Layers
//!
//! [`wire`] packs command arguments. [`ctrl`] owns the mailbox,
//! wake reference and shared DMA buffer. [`gs_mailbox`] handles register
//! ordering and acknowledgments. [manager::Channel] implements
//! [gsa::Manager] over a Trusty [ipc::Packet] for DSP, TPU and AoC.
//! [Controller] implements [gsa::Loader] and [gsa::kdn::Service].
//!
//! ## Who owns what
//!
//! The caller pins image bodies and provisions the DMA domain. The
//! controller keeps the exchange buffer through command completion.
//! KDN updates stage opaque wrapped values until the secure processor
//! completes the transfer. Keep storage quiescent across keyslot changes.
//!
//! ## Concurrency contract
//!
//! Serialize command, DMA and wake reference ownership. Keep the GSA DMA
//! mappings and any submitted firmware body alive while outstanding.
//! On cancellation or a timeout call `recover` to consume the late reply
//! before reusing either mapping. No command is replayed.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | gsa_mbox_init |
//! | handoff | `start` | mask and check response |
//! | run | `acquire`, `load`, `datagram`, `call` | gsa_send_mbox_cmd |
//! | telemetry | `sjtag_status` | gsa_sjtag_get_status |
//! | stop | `release`, `stop` | gsa_data_xfer_finish_locked |
//! | recover | `recover` | complete previous mailbox response |
//!
//! ## Wiring it into a kernel
//!
//! Map GSA nonsecure mailbox MMIO, provide a dedicated DMA buffer,
//! start and acquire before enabling the platform's S2MPU runtime
//! domain. Quiesce that domain before release. The external GSC data
//! interrupt and Trusty management connections belong to the caller.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "google-gsa";
pub mod ctrl;
pub mod error;
pub mod manager;
#[cfg(kani)]
mod proofs;
pub mod wire;
pub use ctrl::{Config, Controller, Datagram, Reply, State};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::Image;
