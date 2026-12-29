//! # halos-exynos-wdt
//!
//! Samsung S3C2410 watchdog on Zuma with optional second-cluster pretimeout.
//!
//! ## Layers
//!
//! [`wire`] selects a prescaler and window from the rate clock.
//! [`Controller`] programs one reset timer and an optional companion
//! interrupt timer. [`watchdog::Router`] owns system controller routing.
//!
//! ## Who owns what
//!
//! Map each watchdog independently and enable both rate and gate clocks.
//! Use the same rate for both watchdogs when paired. The controller takes
//! exclusive ownership of the supplied timers and restores the original
//! PMU routes on stop. The caller owns clock and IRQ registration.
//!
//! ## Concurrency contract
//!
//! Deliver pinned timer callbacks to [`heartbeat::Monitor`] in a
//! serialized order. The software detector and hardware reload have
//! separate owners and independent lifetimes.
//!
//! Serialize all programming and watchdog refreshes. The IRQ handle
//! acknowledges a delivered interrupt. Pass its report to `on_irq` before
//! reconfiguring the timer. A warning reloads only the companion. A
//! failure in `Changing` requires `stop` before attaching again.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | s3c2410wdt_probe |
//! | handoff | `start` | s3c2410wdt_get_bootstatus |
//! | configure | `configure` | s3c2410wdt_set_heartbeat, s3c2410wdt_cpufreq_transition |
//! | start | `start` | s3c2410wdt_start, s3c2410wdt_multistage_wdt_start |
//! | run | `ping`, `on_irq` | s3c2410wdt_keepalive, s3c2410wdt_irq |
//! | suspend | `suspend`, `resume` | s3c2410wdt_syscore_suspend, s3c2410wdt_syscore_resume |
//! | reset | `restart` | s3c2410wdt_restart |
//! | stop | `stop` | s3c2410wdt_stop_intclear, s3c2410wdt_remove |
//! | recover | `stop`, `start` | repeat PMU handoff |
//!
//! ## Wiring it into a kernel
//!
//! Use `Config::zuma` with the measured input frequency. Supply the
//! second mapping for a two-stage watchdog. Before changing the rate,
//! refresh the watchdog. Supply the new frequency to `configure` after
//! the clock change. Suspend refreshes the timers and assumes the
//! platform controls clock retention. Resume restores settings and routes.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod heartbeat;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Cluster, Config, Controller, Detected, Event, IrqHandle, Startup, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result};
pub use wire::{Counter, Mode, Snapshot};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-wdt";
