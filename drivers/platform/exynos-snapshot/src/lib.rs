//! # halos-exynos-snapshot
//!
//! Google GS debug snapshot (DSS) firmware interface. Publishes retained
//! memory, reset causes, per-core state and event records.
//!
//! ## Layers
//!
//! `wire` describes the LP64 header and region geometry. `events` and `quick`
//! encode the two variable tables. `kinfo` publishes the separate pair of
//! kernel information blocks. `ctrl` sequences the exchanges.
//!
//! ## Who owns what
//!
//! The kernel supplies reserved physical memory with stable addresses, an
//! uncached mapping, the effective firmware policy and any event data. The
//! driver writes only to these reservations. The host owns reset, CPU
//! rendezvous, the choice to collect information and how long to keep it.
//!
//! ## Concurrency contract
//!
//! Serialize operations, including panic entry. Start before enabling the
//! DBGC early lockup detector. While running, the detector may independently
//! update the two arrays at 0x440 and 0x480. Quiesce it before restarting.
//! Firmware consumes the completed records at reset.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach |  `Controller::new`  |  dbg_snapshot_rmem_setup |
//! | handoff | `Controller::previous` | dbg_snapshot_get_val_offset |
//! | start | `Controller::start` | dbg_snapshot_fixmap, dbg_snapshot_init_utils |
//! | monitor | `Controller::register_lockup`, `Controller::lockup_status` | hardlockup_debugger_probe, hardlockup_debug_bug_handler |
//! | write | `Controller::record`, `Controller::context` | dbg_snapshot_log, dbg_snapshot_save_context |
//! | suspend | `Controller::begin_callback`, `Controller::end_callback`, `Controller::suspend_timing` | dbg_snapshot_dev_pm_cb_start, dbg_snapshot_dev_pm_cb_end |
//! | stop | `Controller::finish` | dbg_snapshot_restart_handler, dbg_snapshot_panic_handler |
//! | release | `Controller::stop` | withdraw publication after isolation |
//!
//! ## Wiring it into a kernel
//!
//! Give each enabled region once. Supply physical bus addresses without IOMMU
//! translation. Recover prior data before `start`. Select `Mode::Quick` only
//! if the platform permits quick dump and supply a separate table. The
//! controller never follows a pointer from firmware. Keep reservations pinned
//! through reset even after dropping the controller.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub use ctrl::{lockup, suspend};
pub mod error;
pub mod events;
pub mod kinfo;
#[cfg(kani)]
mod proofs;
pub mod quick;
pub mod wire;
pub use ctrl::{Config, Controller, Exit, Mode, State, sjtag_enabled};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use events::{Event, Format, Kind};
pub use wire::{Item, Previous, Region};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-snapshot";
