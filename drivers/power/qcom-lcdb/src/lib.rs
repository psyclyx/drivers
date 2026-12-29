//! # halos-qcom-lcdb
//!
//! Qualcomm PM6150L LCD bias boost, LDO and inverting charge pump.
//!
//! ## Layers
//!
//! [`wire`] computes representable voltages for both rails and the
//! shared boost converter. [`profile`] encodes per-rail and sequencer
//! options. [`Controller`] owns one QPNP peripheral and all three outputs.
//!
//! ## Who owns what
//!
//! The platform supplies the PMIC page, startup requirements and any
//! touch-wake signal routing. Voltage values are positive magnitudes
//! in µV, including the negative output. The module has one shared enable.
//! The owner combines requests from both display consumers.
//!
//! ## Concurrency contract
//!
//! Serialize all page access. Handle the short-circuit interrupt in a
//! worker after masking its parent, then acknowledge the SPMI latch. If
//! a future is canceled in `Changing`, recover the transport and call
//! `stop` before using the converter again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | qpnp_lcdb_regulator_probe |
//! | handoff | `start` | qpnp_lcdb_hw_init |
//! | configure | `configure`, `set_outputs` | qpnp_lcdb_init_bst, qpnp_lcdb_init_ldo, qpnp_lcdb_init_ncp |
//! | start | `enable` | qpnp_lcdb_enable, qpnp_lcdb_set_voltage_step |
//! | suspend | `touch_wake` | qpnp_lcdb_ttw_enter |
//! | service | `on_irq` | qpnp_lcdb_sc_irq_handler |
//! | stop | `disable`, `stop` | qpnp_lcdb_disable |
//! | recover | `clear_lockout` | short-circuit retry budget reset after quiet interval |
//!
//! ## Wiring it into a kernel
//!
//! Use [`wire::output`] for an inclusive voltage request, then submit
//! both setpoints to [`Controller::set_outputs`]. Choose a safe profile
//! before enabling a cold panel. A live firmware handoff preserves both
//! bias voltages. On entry to touch wake the controller snapshots every
//! field it changes so independent PMICs do not share restore data.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod profile;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Event, Retries, State, Timeouts, Timings};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use profile::{Delay, Profile, Pull, Skip, SoftStart, StageSettings, Wake, WakePeriod};
pub use wire::{Outputs, Rail, Status, Voltages};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-lcdb";
