//! # halos-exynos-csiphy
//!
//! Exynos camera receiver isolation, SYSREG reset, D-PHY and C-PHY.
//!
//! ## Layers
//!
//! [`wire`] derives the receiver timing and validates hardware profiles.
//! [`regs`] describes the clock, data, bias and reset windows. [`lanes`]
//! programs individual pairs and trios. [`ctrl`] owns the shared domain.
//! [`Trios`] adds the staged three-trio receiver with optional paired
//! slices and explicit caller-supplied tuning.
//!
//! ## Who owns what
//!
//! A [`Controller`] owns the receivers sharing one bias and isolation
//! domain. The kernel supplies their mappings, optional reset bits and
//! an isolation vote callback. Pass one controller per independently
//! gated domain. The shared controller makes no address or reset bit
//! assignment decisions. There is no DMA.
//!
//! ## Concurrency contract
//!
//! A single owner serializes all channels and shared SYSREG accesses.
//! Synchronize other SYSREG users externally. No IRQ handler is required.
//! An interrupted calibration retains its isolation vote. Call
//! [`Controller::stop`] before retrying.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | exynos_mipi_phy_probe |
//! | Vote | [`Controller::power_on`] | exynos_mipi_phy_power_on |
//! | Calibrate | [`Controller::start`] | exynos_mipi_phy_configure |
//! | Power down | [`Controller::stop`] | exynos_mipi_phy_power_off |
//! | Prepare GS trios | [`Trios::prepare`] | ispfe_hw_get, ispfe_phy_up |
//! | Optional paired link | [`Trios::enable_pair`], [`Trios::lock`] | ispfe_combo_up |
//! | Primary link | [`Trios::enable`] | ispfe_link_up |
//! | Stop GS trios | [`Trios::stop`] | ispfe_phy_down |
//!
//! ## Wiring it into a kernel
//!
//! Provide the PMU gate through the callback. Select the actual receiver
//! profile and analog timing from hardware documentation. The GS power-only
//! path uses [`Controller::power_on`] when a different component supplies
//! the tuning. Start the receiver before enabling sensor traffic and
//! stop only after the sensor and CSI link are quiet.
//!
//! For the GS three-trio path, supply [`TrioSetup`] to [`Trios::prepare`]
//! before programming the image writer. If a companion exists, call
//! [`Trios::enable_pair`], start the paired CSI receiver and await
//! [`Trios::lock`]. Start the primary receiver before [`Trios::enable`].
//! Call [`Trios::stop`] on the primary after both links are idle.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "exynos-csiphy";
pub mod ctrl;
pub mod error;
pub mod lanes;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::trio::{Companion, TrioPhase, TrioSetup, TrioTuning, Trios};
pub use ctrl::{Channel, Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab};
pub use lanes::{Bank, Parameter, Trim};
pub use wire::{Plan, Profile, Settle, Timing};
