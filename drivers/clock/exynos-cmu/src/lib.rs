//! # halos-exynos-cmu
//!
//! Zuma clock management units and PMU clock outputs.
//!
//! ## Layers
//!
//! [`id`] and [`Cmu`] name the hardware. [`wire`] handles rates.
//! [`Controller`] implements [`clock::Provider`] across all supplied units.
//!
//! ## Who owns what
//!
//! The host maps individual banks, keeps the requested power domains
//! and upstream PLLs running and owns one [`clock::Manager`] for shared
//! outputs. The provider owns the programmable mux, divider and gate
//! fields. PMU pad writes use a borrowed [`syscon::Syscon`].
//!
//! ## Concurrency contract
//!
//! Serialize requests and external power transitions. Polling is bounded.
//! After cancellation or a failed change, run [`Controller::recover`]
//! before accepting more requests. There is no interrupt handler.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | zuma_clock_probe |
//! | handoff | `start` | cal_vclk_qch_init |
//! | configure | `set_rate`, `set_parent` | vclk_set_rate, ra_set_div_mux |
//! | run | `request`, `rate` | cal_vclk_enable, ra_recalc_rate |
//! | stop | `stop` | restore inherited Q-channel modes |
//! | recover | `recover` | reapply the last stable fields |
//!
//! ## Wiring it into a kernel
//!
//! Map each needed bank exactly once. A bank may be omitted when no
//! active path uses it. Pass the PMU for CLKOUT or the unit value for
//! CMU-only operation. Resolve overlapping numbers with [`Clock::named`].
//! Use firmware DVFS services for voltage domains and shared PLLs.
#![no_std]
#![forbid(unsafe_code)]
mod bank;
mod change;
mod ctrl;
pub mod error;
mod graph;
pub mod id;
#[cfg(kani)]
mod proofs;
mod rate;
pub mod regs;
mod tree;
pub mod wire;
pub use bank::Cmu;
pub use clock::{Demand, Provider};
pub use ctrl::{Bank, Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use tree::{Address, Clock, Step};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-cmu";
