//! # halos-pm8008
//!
//! Qualcomm PM8008 LDOs and shared chip enable.
//!
//! ## Layers
//!
//! [`wire`] maps voltage requests and decodes mode, ready and OCP flags.
//! [`Controller`] manages the two QPNP slave IDs and seven LDO votes.
//! It implements [`regulator::demand::Provider`] for shared clients.
//! The I²C PMIC bridge supplies [`spmi::Spmi`] over a physical I²C bus.
//!
//! ## Who owns what
//!
//! The caller provides slave IDs, upstream supply constraints and power
//! order. Raise the appropriate input to at least the voltage returned by
//! [`Limits::input_uv`] before increasing the output. L1 and L2 share
//! one input, L3 and L4 share another. The controller holds the standalone
//! chip vote separately from the LDO enables.
//!
//! ## Concurrency contract
//!
//! Give a single worker exclusive use of the two register maps. After
//! a canceled or failed update, check [`State`] and call `restore` if the
//! change is unfinished. Quiesce the bus and retain the upstream supplies
//! and the same clock across retries of [`Controller::restore`].
//! Mask the OCP summary in hard IRQ context and
//! clear its PMIC latch after `on_irq` completes.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | pm8008_regulator_probe |
//! | handoff | `start` | pm8008_chip_init_regulator, pm8008_register_ldo |
//! | configure | `set_voltage`, `set_load`, `set_mode` | pm8008_regulator_set_voltage, pm8008_regulator_set_load |
//! | start | `set_enabled`, `vote_chip` | pm8008_regulator_enable, pm8008_chip_aggregate |
//! | service | `status`, `on_irq` | pm8008_ocp_irq, pm8008_ldo_cb |
//! | sleep | `suspend`, `resume` | pm8008_chip_suspend, pm8008_chip_resume |
//! | stop | `stop` | release configuration to next owner |
//! | recover | `restore` | rollback to last completed update |
//!
//! ## Wiring it into a kernel
//!
//! All voltage requests and limits are inclusive and expressed in µV.
//! The requested range is intersected with caller limits before rounding
//! to a supported 8 mV step. [`Controller::settings`] works in suspend.
//! CHIP_ENABLE and the individual LDO enables remain unchanged on handoff.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
mod demand;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Retries, Settings, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Drive, Limits, Rail, Reading, Supply};
/// Diagnostic name.
pub const DEVICE: &str = "pm8008";
