//! # halos-qcom-qce
//!
//! Qualcomm Crypto Engine 5.3 and later 5.x engines over BAM.
//!
//! ## Layers
//!
//! [`request`] describes supported transactions. [`wire`] handles byte
//! order, formatted CCM associated data and result dumps. [`Controller`]
//! owns the transfer state for one assigned [`dma::bam::Engine`].
//!
//! ## Who owns what
//!
//! The caller supplies the mapped core, authorized register bus address,
//! BAM pipe pair and a private DMA workspace. It manages clocks, power,
//! bus bandwidth, IOMMU mappings, key policy and application buffers.
//! Use the exact same pair number in the BAM lock group and [`Config`].
//! The consumer pipe is twice the pair number, the producer one higher.
//!
//! ## Concurrency contract
//!
//! Serialize one transaction per pair. Shared engines need BAM command
//! support and arbitration. Direct MMIO requires exclusive access.
//! A caller must retain DMA mappings until completion or a successful
//! stop. Synchronize payloads before submission and after completion.
//! Keep plaintext private until authentication succeeds. Wipe rejected
//! output, and never log registers or DMA containing real keys.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | qce_open |
//! | handoff | start | _probe_ce_engine |
//! | configure | start | qce_sps_init |
//! | start | submit | qce_ablk_cipher_req, qce_process_sha_req, qce_aead_req |
//! | run | poll, execute | _sps_producer_callback |
//! | stop | stop | qce_sps_exit |
//! | recover | after_reset | qce_close, qce_open |
//!
//! ## Wiring it into a kernel
//!
//! Provide at least [`wire::WORKSPACE`] aligned bytes plus the CCM space
//! reported by [`wire::workspace`]. [`Controller::submit`] consumes
//! descriptor scratch only until return. Drive completions with
//! [`Controller::poll`] after BAM interrupts or use bounded
//! [`Controller::execute`]. After cancellation, resume polling or stop
//! before reuse. Reset a non-quiescent pair before releasing its resources.
#![no_std]
#![forbid(unsafe_code)]
mod command;
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod request;
mod transfer;
pub use transfer::{MAX_DESCRIPTORS, Requirements};
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Port, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use regs::Engines;
pub use request::{Job, Operation};
pub use wire::Report;
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qce";
