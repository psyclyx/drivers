//! # halos-arm-memlat
//!
//! Arm pinned memory and compute monitors with CPU, cache and fabric votes.
//!
//! ## Layers
//!
//! [Controller] samples [perf::Counters] on one CPU. The same immutable
//! [Sample] feeds any number of [Policy] consumers. [Votes] and [bandwidth]
//! apply their decisions through clock and interconnect providers.
//!
//! ## Who owns what
//!
//! Hosts provide event IDs, clocks, interconnect paths, thresholds and
//! ordered tables. Each controller owns the events it binds. It consumes
//! a scheduled tick or explicit poll. The counter provider handles IRQs.
//!
//! ## Concurrency contract
//!
//! Serialize ticks and idle entry with local counter service. Copy completed
//! samples to the shared governor worker. Use one clock manager port or
//! interconnect slot per governor. Recover interrupted updates before reuse.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | memlat_cpu_grp_probe |
//! | handoff | start | init_common_evs, gs_perf_mon_cpuhp_up |
//! | sample | tick, poll | update_counts, gs_perf_mon_tick_update_counters |
//! | idle | idle, wake | memlat_idle_read_events, vendor_update_event_cpu_idle_enter |
//! | run | aggregate, Votes::apply, bandwidth | devfreq_memlat_get_freq, gs_governor_dsulat_compute_freq |
//! | recover | Votes::recover | restore committed clock requests |
//! | stop | stop | free_common_evs, gs_perf_mon_cpuhp_down |
//!
//! ## Wiring it into a kernel
//!
//! Start after enabling counters. At CPU idle notify [Controller::idle]
//! before losing register access. Stop before taking a CPU offline. A worker
//! can use [Cadence] to rate-limit updates. Supply only live samples to
//! [aggregate]. Frequency keys use kHz. The [Rule] determines the lookup
//! resolution and direction. All stall and writeback thresholds use basis
//! points. Withdraw clock and path votes before stopping their providers.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod governor;
pub mod output;
#[cfg(kani)]
mod proofs;
pub mod sample;
pub use ctrl::{Cadence, Config, Controller, State};
pub use error::{Error, Fault, Invalid, Result};
pub use governor::{
    Cache, Decision, Filter, Point, Policy, Rule, Stall, Table, Writeback, aggregate,
};
pub use output::{Secondary, Unit, Votes, bandwidth};
pub use sample::{Counts, Decrease, Events, Fields, Sample};
/// Diagnostic name.
pub const DEVICE: &str = "arm-memlat";
