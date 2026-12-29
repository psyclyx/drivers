//! # halos-qcom-imem
//!
//! Words in the internal memory of Qualcomm processors through which the
//! kernel, the boot code, the modem and debug tools leave each other notes.
//!
//! ## Layers
//!
//! [`regs`] has the layout of each record. [`download`] says what happens
//! after a crash, [`usb`] under which USB identity, and [`kernel`] where
//! the kernel is. [`boot`] has the times of the bootloader and [`remote`]
//! two notes about remote processors.
//!
//! ## Who owns what
//!
//! Every record is a node of its own below `qcom,msm-imem`. The caller
//! maps the nodes and passes the size of each. The register behind
//! [`download::Dump`] is not in this memory, only the secure monitor
//! writes it. Other records of the same memory have their own drivers:
//! the dump table qcom-memdump, the image list qcom-pas and the restart
//! reason qcom-pshold.
//!
//! ## Concurrency contract
//!
//! One writer per record. There is no interrupt and no state here: every
//! function finishes its record or returns an error, after which
//! it can be called again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | boot | boot::Stats::load, kernel::Slide::publish | print_boot_stats, store_kaslr_offset |
//! | configure | download::Target::store, download::Dump::store | set_download_dest, qcom_dload_probe |
//! | run | remote::timeouts_disabled, remote::modem_partitions, usb::Identity::store | qcom_pil_timeouts_disabled, add_mpss_dsm_mem_ssr_dump, dwc3_msm_update_imem_pid |
//! | crash | download::Dump::store | qcom_dload_panic |
//! | restart | download::Dump::store with None | qcom_dload_reboot |
//! | recover | the same call again | none |
//!
//! ## Wiring it into a kernel
//!
//! At boot read the times and publish the slide. Choose the dump mode while
//! starting, so that a hang is caught too, and set it to none on the way to an
//! orderly restart. Loaders of remote processors ask
//! [`remote::timeouts_disabled`] before they wait.
#![no_std]
#![forbid(unsafe_code)]
pub mod boot;
pub mod download;
pub mod error;
pub mod kernel;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod remote;
pub mod usb;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-imem";
