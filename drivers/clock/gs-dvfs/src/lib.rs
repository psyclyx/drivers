//! # halos-gs-dvfs
//!
//! Google Tensor ACPM DVFS, firmware voltage map and shared fast-rate
//! tables. Linux cal-if/acpm_dvfs.c, fvmap.c and gs-devfreq.c.
//!
//! ## Layers
//!
//! [`map`] validates firmware tables in a caller-owned SRAM snapshot.
//! [`opp`] matches ECT frequency levels to FVMAP voltages.
//! [`ctrl`] submits plugin requests and stages asynchronous votes.
//! [`cpu`] coordinates ACME cluster changes with thermal and idle controls.
//! [`clocks`] provides shared minimum-rate votes through [`clock::Provider`].
//! [`devfreq`] orders linked frequency transitions and manages suspend votes.
//! [`constraints`] drives the separate frequency-constraint interface.
//!
//! ## Who owns what
//!
//! One [`Controller`] owns a domain. The platform provides the RPC and
//! optional [`ipc::StateTable`] channels and the firmware domain count,
//! selects which domains may use fast votes, and coordinates clock gating,
//! operating point constraints and power limits. No startup rate or
//! voltage margin is imposed on firmware.
//!
//! ## Concurrency contract
//!
//! Serialize each domain and publish only after completing shared table
//! writes. Normal RPC uses the transport timeout. Fast requests only
//! replace a vote. The actual frequency can differ because other
//! constraints apply. Read the running value before assuming a change
//! has taken effect. Reconcile requests after a failed notification.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `Map::new`, `domain`, `Controller::new` | fvmap_copy_from_sram |
//! | handoff | `start` | exynos_acpm_get_rate |
//! | configure | `initial`, `margin`, `policy` | exynos_acpm_set_init_freq |
//! | start | `set_rate`, `request` | exynos_acpm_set_rate |
//! | run | `rate`, `rates`, `wait_running` | async_dvfs_get_running_freq |
//! | stop | `release`, `stop` | clear the asynchronous request |
//! | recover | `start` | resample the hardware rate |
//!
//! ## Wiring it into a kernel
//!
//! Read the ACPM FVMAP export once after firmware boot. Rebuild its
//! views after any firmware replacement. Use a four-word queue for
//! normal requests and a paired state table for asynchronous rates.
//! The asynchronous index is the low 16 bits of the ACPM clock ID.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "gs-dvfs";
pub mod clocks;
pub mod constraints;
pub mod cpu;
pub mod ctrl;
pub mod devfreq;
pub mod error;
pub mod map;
pub mod opp;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Controller, Margin, Rates, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use map::{Domain, Map, Member, Point};
