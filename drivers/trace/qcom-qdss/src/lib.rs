//! # halos-qcom-qdss
//!
//! Qualcomm QDSS control and status registers (CSR) and external hardware events.
//!
//! ## Layers
//!
//! [`Features`] describes a CSR or its always-on timestamp variant.
//! [`Controller`] programs a single aperture through the shared
//! [`coresight::Access`] software lock. [`wire`] encodes the USB controls
//! and trace byte threshold. [`stream`] drains ETR memory to USB requests.
//!
//! ## Who owns what
//!
//! The host supplies an authorized, exclusive mapping, power, resource
//! votes for selected hardware events and the APB clock. It connects a
//! trace sink and, for hardware USB offload, owns the BAM and USB pipes.
//! Only the four STM hardware event control banks can be selected here.
//!
//! ## Concurrency contract
//!
//! Serialize each instance, including timestamp captures. Stop sources
//! before suspend, changing routes or disabling a sink. The trace counter
//! raises an edge to the host interrupt controller with no CSR status or
//! acknowledge register. Pass accumulated edge counts to [`stream::Reader::on_irq`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | csr_probe |
//! | configure | start | csr_parse_of_data |
//! | run | events, counter, usb, timestamp | coresight_csr_hwctrl_set, coresight_csr_set_byte_cntr, msm_qdss_csr_enable_bam_to_usb, timestamp_show |
//! | run | admit | coresight_csr_set_etr_atid |
//! | run | connect, reader, disconnect | usb_bypass_start, usb_read_work_fn, usb_bypass_stop |
//! | stop | suspend, stop | msm_qdss_csr_disable_flush, msm_qdss_csr_disable_bam_to_usb |
//! | recover | resume | restore owned routes after clock or power loss |
//!
//! ## Wiring it into a kernel
//!
//! Declare features for each window separately. Keep the host resources
//! alive until stop succeeds. Supply a byte count divisible by eight and
//! initialize the edge handler before arming. Use a separate controller
//! for the always-on window, whose capture words alias the main USB pair.
//! The host translates the returned ticks using its clock frequency.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
pub mod error;
pub mod function;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod stream;
pub mod wire;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Block, Features, Router, Usb};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qdss";
