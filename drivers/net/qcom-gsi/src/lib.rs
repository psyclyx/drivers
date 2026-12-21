//! # pure-qcom-gsi
//!
//! GSI 2.11, the Generic Software Interface used by Qualcomm IPA 4.11. This family implements AP channel and event-ring ownership, command processing and the GPI and GCI DMA data paths.
//!
//! ## Layers
//!
//! [`regs`] gives the AP register map. [`wire`] encodes transfer descriptors and reads events. [`Controller`] manages commands and IRQs. One [`Queues`] owns each event ring and the transfer rings sharing its credits.
//!
//! ## Who owns what
//!
//! The caller pins all payloads and ring allocations, supplies transaction slots and owns the firmware and power domains. Keep segments device-ready until their completion or cancellation is returned. [`Queues::into_buffers`] returns the rings after shutdown.
//!
//! ## Concurrency contract
//!
//! Serialize commands and resource allocation through one controller. Each queue group has one data-path owner. A separate handler may use [`IrqHandle::take_irq`] and deliver snapshots to [`Controller::on_irq`]. Serialize that delivery with controller polling. Event consumers may also poll independently.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | gsi_init |
//! | Firmware | [`Controller::prepare`], [`Controller::enable`] | gsi_configure_regs, gsi_enable_fw |
//! | Handoff | [`Controller::handoff`] | gsi_setup |
//! | Allocate | [`Controller::setup`] | gsi_channel_setup_one |
//! | Run | [`Controller::start`], [`Queues::submit`], [`Queues::poll`] | gsi_channel_start, gsi_queue_xfer, gsi_process_chan |
//! | Pause | [`Controller::stop`] | gsi_channel_stop |
//! | Reset | [`Controller::reset`] | gsi_channel_reset |
//! | Release | [`Controller::release`], [`Controller::shutdown`] | gsi_channel_teardown_one, gsi_teardown |
//!
//! ## Wiring it into a kernel
//!
//! Map the GSI aperture, supply the IPA peripheral address only when programming the firmware interface, then load trusted firmware through the platform. A bootloader-owned image can go straight to handoff. Provide hardware endpoint assignments to [`Channel`] and [`EventRing`]. Drain completions before graceful shutdown or reclaim abandoned tags with [`Queues::cancelled`] after reset or release.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-gsi";
mod command;
mod config;
mod ctrl;
mod error;
mod irq;
pub mod offload;
pub use offload::Offload;
mod program;
#[cfg(kani)]
mod proofs;
mod queue;
pub mod regs;
pub mod wire;
pub use command::{FlowState, Remote, RemoteOp, RemoteReply};
pub use config::{Channel, ChannelKind, EventRing, Prefetch};
pub use ctrl::{Config, Controller, Detected, Retries, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Irq, IrqHandle};
pub use queue::{Buffers, Completion, Group, Pending, QueueState, Queues, RingBuffers, Slot};
pub use wire::{Code, Part};
