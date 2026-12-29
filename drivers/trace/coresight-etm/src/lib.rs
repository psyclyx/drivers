//! # halos-coresight-etm
//!
//! Arm ETMv4 and Embedded Trace Extension (ETE) CPU instruction trace.
//!
//! ## Layers
//!
//! [`Memory`] uses a register window. [`System`] uses CPU trace system
//! registers. Both use the shared [`coresight::Claim`] protocol.
//! [`Config::plan`] checks resource limits from [`Caps`].
//! [`Controller`] manages trace enable, filtering and power transitions.
//!
//! ## Who owns what
//!
//! Supply system register access on the associated CPU and an exclusive,
//! authorized trace path. The host manages the context lock with CPU PM.
//! Reserve an ATB ID whenever the CPU implements one. The host controls
//! which instruction ranges, levels and identifiers may be traced and
//! keeps the source, sinks and buffers in the same authorization domain.
//!
//! ## Concurrency contract
//!
//! Pin control futures to their CPU for the entire operation, including
//! waits. Serialize with CPU power changes, local trace-buffer interrupts
//! and other trace users. Each CPU has one owner. This unit has no driver
//! interrupt. A local buffer uses a separate per-CPU handler.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new, identify | etm4_init_csdev_access, etm4_init_arch_data |
//! | configure | Config::plan, configure | etm4_parse_event_config, etm4_set_event_filters |
//! | start | start | etm4_enable_hw, exynos_etm_enable |
//! | stop | stop | etm4_disable_hw, exynos_etm_disable |
//! | suspend | suspend | etm4_cpu_pm_notify |
//! | recover | resume | etm4_starting_cpu |
//!
//! ## Wiring it into a kernel
//!
//! Prepare the sink and trace path before starting the CPU source. Stop
//! the source before draining the path. Preserve the configuration tables
//! across suspend. Call stop after an interrupted transition to finish
//! teardown. Keep downstream resources reserved until that succeeds.
//! Never change CPU trace context locks or hardware authorization here.
#![no_std]
#![forbid(unsafe_code)]
mod caps;
mod ctrl;
pub mod error;
pub mod filter;
mod port;
mod program;
pub use program::Snapshot;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use caps::{Arch, Caps, Features, Resources};
pub use ctrl::{Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use filter::{Context, Filter, Match, Point, Range, Scope};
pub use port::{Interface, Memory, System};
pub use wire::{Clock, Config, Counter, Events, Period, Plan, QElements, Shot};
/// Diagnostic name.
pub const DEVICE: &str = "coresight-etm";
