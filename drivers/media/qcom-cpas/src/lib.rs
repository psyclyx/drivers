//! # halos-qcom-cpas
//!
//! Qualcomm camera power and AHB subsystem for Titan 520, 540 and 545, and
//! Titan 1080 in [`v1080`].
//!
//! ## Layers
//!
//! [`wire`] identifies revisions and decodes faults, [`regs`] names
//! both hardware windows, [`ctrl`] handles power handshakes and
//! shared arbitration registers. [`vote`] combines traffic and
//! clock requests on a caller-supplied topology.
//!
//! ## Who owns what
//!
//! [`Controller`] owns one pair of mappings. Clients share a [`Votes`]
//! instance under the same owner. Keep the external resource manager
//! in charge of clocks, power domains, interrupt delivery, interconnect
//! vote identifiers and registration of individual clients.
//!
//! ## Concurrency contract
//!
//! Serialize traffic changes and power transitions. Only [`IrqHandle`]
//! may acknowledge interrupts outside that owner. Deliver snapshots
//! in order to [`Controller::on_irq`]. Synchronize IRQs before stopping
//! the NoC or removing its clocks.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | cam_cpas_hw_probe |
//! | Clock and bandwidth | [`Votes::change`] | cam_cpas_util_apply_client_axi_vote |
//! | Enable | [`Controller::start`] | cam_cpastop_poweron |
//! | Fault | [`Controller::poll`] | cam_cpastop_work |
//! | Quiesce | [`Controller::stop`] | cam_cpastop_qchannel_handshake |
//!
//! ## Wiring it into a kernel
//!
//! Use [`publish::Manager`] to bind a traffic tree to clock outputs
//! and interconnect paths or apply [`Change`] values separately.
//! Apply external votes before the first start and before each increase.
//! Quiesce each client before reducing its vote. During the final release,
//! leave the clocks on until [`Controller::stop`] succeeds. Both power-up
//! and downward vote changes support retry. See the crate README.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "qcom-cpas";

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod publish;
pub mod regs;
pub mod v1080;
pub mod vote;
pub mod wire;
pub use ctrl::{Config, Controller, IrqHandle, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use vote::{Bandwidth, Change, Clock, History, Merge, Node, Path, Plan, Policy, Votes};
pub use wire::{Capabilities, Irq, Port, Qos, Revision, SlaveFault, Tfe2};
