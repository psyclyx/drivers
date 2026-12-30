//! # halos-ath10k
//!
//! Integrated Qualcomm WCN3990 64-bit SNOC WLAN transport, firmware
//! service negotiation and data path.
//!
//! ## Layers
//!
//! [`target`] supplies the WLFW configuration. [`ce`] drives the copy
//! engines. [`htc`] binds and flow-controls firmware endpoints.
//! [`wmi`] negotiates resources and manages ordinary station and AP
//! operations. [`htt`] owns TX descriptor IDs and the RX pool. These
//! layers and optional [`wdi`] IPA acceleration share a single [`Controller`] for MMIO and CE ownership.
//!
//! ## Who owns what
//!
//! The host supplies clocks, subsystem boot, WLFW and DMS sessions,
//! board data, regulatory and security policy, IRQ routing, and
//! non-overlapping DMA mappings. [`wmi::Firmware`] holds a host arena.
//! [`htt::Data`] holds the data descriptor bank and receive buffers.
//! The caller pins external payloads through completion or isolation.
//! Keep every live mapping pinned across system sleep.
//!
//! ## Concurrency contract
//!
//! Deliver CE snapshots from [`ce::IrqHandle`] to [`Controller::on_irq`].
//! Serialize management, TX submissions and receive polling on one owner.
//! After startup use [`wmi::Management::poll`], forwarding [`Rx::Htt`]
//! payloads to [`htt::Data::process`]. Control waits process completions
//! and deliver unrelated frames through the supplied callback. Continue a
//! cancelled command with [`wmi::Management::finish`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Controller::new` | ath10k_snoc_probe |
//! | handoff | `target::configuration` | ath10k_snoc_wlan_enable |
//! | reset | `configure`, `start_htc` | ath10k_snoc_init_pipes, ath10k_htc_start |
//! | configure | `start_wmi` | ath10k_wmi_cmd_init |
//! | start | `start_htt` | ath10k_htt_setup |
//! | run | `issue`, `transmit`, `poll` | mac.c, htt_tx.c, htt_rx.c |
//! | offload | `wdi::Offload` | ol_txrx_ipa.c, htt_h2t.c |
//! | sleep | `suspend`, `resume` | ath10k_wow_op_suspend, ath10k_wow_op_resume |
//! | stop | `quiesce` | ath10k_snoc_hif_stop |
//! | recover | `after_reset` | ath10k_core_stop, ath10k_snoc_hif_power_down |
//!
//! ## Wiring it into a kernel
//!
//! Wait for WLFW readiness. Configure its service routes, then select
//! mission mode. For ICNSS2 Adrastea select [`Profile::ADRASTEA`] or
//! [`Profile::Adrastea`] and use the same [`Profile`] for WLFW,
//! [`Controller::with_profile`], [`htt::Layout::bytes_for`] and
//! [`htt::Data::with_profile`]. Run [`Controller::start`] to initialize CE, HTC,
//! WMI and HTT. Keep one [`wmi::Management`] per firmware epoch. Before
//! mode off, quiesce the host and mask external interrupts. After reset
//! or isolation call `after_reset` on the controller, data, firmware and
//! management owners. See the crate README and `tests/stack.rs`.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Device name for diagnostics.
pub const DEVICE: &str = "ath10k";

pub mod board;
pub mod ce;
pub mod htc;
pub mod htt;
#[cfg(kani)]
mod proofs;
pub mod wdi;
pub mod wmi;
pub use htc::{Htc, Rx, Service};
pub mod ctrl;
pub use ctrl::{Config, Controller, Escalation, State, Timeouts};
pub mod error;
pub mod regs;
pub mod target;
pub use error::{Error, Fault, Flaw, Invalid, Result, Unsupported, Vocab, Wait};
pub use target::{Depths, Engine, Profile};
