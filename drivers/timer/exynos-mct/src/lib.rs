//! # halos-exynos-mct
//!
//! Samsung multi-core timer v3 free-running counter and clock events.
//!
//! ## Layers
//!
//! [`wire`] computes the RTC increment, compensation and event periods.
//! [`Controller`] owns clock setup and lends out one [`Comparator`] per
//! selected bit. Each comparator has a separate IRQ and enable handshake.
//!
//! ## Who owns what
//!
//! Supply the input and RTC rates, divider, mapped byte length and
//! comparator ownership mask. The caller controls the gate, assigns IRQs
//! to CPUs and chooses whether to register the counter as a clocksource.
//! A zero mask provides the clocksource alone.
//!
//! ## Concurrency contract
//!
//! Call `comparators` once to partition the bank across CPUs. Each owner
//! serializes its own programming with IRQ service. Mask a CPU's interrupt
//! before reprogramming, offlining or cancelling an operation. The IRQ
//! handle returns an acknowledged comparator number to its event owner.
//! A separate clock must drive the bounded enable handshake.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | new | exynos_timer_resources |
//! | configure | start | exynos_mct_set_compensation, exynos_mct_frc_start |
//! | start | comparators, arm | exynos_mct_starting_cpu, exynos_mct_comp_start |
//! | run | counter, take_irq | exynos_frc_read, exynos_mct_comp_isr |
//! | stop | shutdown, stop | mct_set_state_shutdown, exynos_mct_dying_cpu |
//! | suspend | suspend, resume | mct_set_state_suspend, exynos_frc_resume |
//! | recover | shutdown, stop | exynos_mct_comp_stop |
//!
//! ## Wiring it into a kernel
//!
//! After startup, arm individual comparators for one-shot or circular
//! operation. A CPU going offline shuts down its comparator. Drop all
//! comparator handles before system suspend. Resume restores the source
//! and leaves events stopped until the caller supplies fresh deadlines.
//! After an interrupted arm or shutdown, repeat shutdown on that comparator.
//! After an interrupted global transition, retry stop before start.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{
    Comparator, Comparators, Config, Controller, Counter, Detected, IrqHandle, State, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use wire::{Mode, Rate};
/// Diagnostic name.
pub const DEVICE: &str = "exynos-mct";
