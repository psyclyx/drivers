//! # halos-gs-tmu
//!
//! Google Tensor TMU v3. Linux gs_tmu_v3.c and exynos_acpm_tmu.c.
//!
//! ## Layers
//!
//! [`wire`] describes the four-word ACPM plugin ABI. [`ctrl`] negotiates
//! the plugin and lends a [`Zone`] to one caller at a time. [`irq`] reads
//! the per-probe status of shared interrupt lines. [`governor`] controls
//! firmware policy parameters. [`mpmm`] selects individual CPU cores and
//! reads their cluster settings. [`calibration`] reads ECT trips and
//! [`pi`] supports either firmware or host power allocation.
//! [`metrics`] reads the time-in-state buckets
//! and [`trace`] decodes a GOV_DBG SRAM snapshot.
//!
//! ## Who owns what
//!
//! Firmware owns measurement, hardware programming and interrupt clearing.
//! The platform supplies the ACPM endpoint, zone count, probe masks, trip
//! settings and thermal policy. Probe IDs do not imply a zone number.
//!
//! ## Concurrency contract
//!
//! Serialize requests, including those for different zones. Use the
//! independent read-only [`irq::Monitor`] from hard IRQ context. Mask
//! the parent while a worker samples pending zones and clears each one.
//! Sample every owner of a shared line before rearming. A cancelled
//! statistics read may leave a snapshot open. An interrupted
//! [`Zone::retune`] can leave the trip or zone control disabled.
//! Restore the transport and use [`Controller::thaw`] promptly
//! before retrying the operation.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | gs_tmu_probe |
//! | handoff | `start` | exynos_acpm_tmu_set_init |
//! | configure | `Zone::configure` | gs_tmu_initialize |
//! | start | `Zone::enable` | gs_tmu_control |
//! | update | `Zone::retune` | gs_tmu_set_trip_temp |
//! | run | `temperature`, `service`, `residency` | gs_tmu_work, thermal_metrics |
//! | stop | `suspend`, `resume`, `stop` | application processor handoff |
//! | recover | `start` | re-initialize the plugin and release outstanding snapshots |
//!
//! ## Wiring it into a kernel
//!
//! Bind a four-word RPC channel with transport timeouts. Configure zones
//! before enabling monitoring. Treat a failed multi-command setup as
//! partially applied and repeat it before use. Stopping this client
//! leaves thermal protection active. Disable individual zones explicitly
//! only while another owner provides thermal coverage.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "gs-tmu";
pub mod calibration;
pub mod ctrl;
pub mod error;
pub mod governor;
pub mod irq;
pub mod metrics;
pub mod mpmm;
pub mod pi;
#[cfg(kani)]
mod proofs;
pub mod trace;
pub mod wire;
pub use ctrl::{Capabilities, Controller, State, Temperature, Trip, Trips, Zone};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
