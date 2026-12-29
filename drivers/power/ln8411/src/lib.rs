//! # halos-ln8411
//!
//! Lion Semiconductor LN8411 A1/B0 switched-capacitor converter.
//!
//! ## Layers
//!
//! [`wire`] decodes the monitor and status registers. [`ctrl`] handles
//! interlocked converter transitions. [`direct`] calculates set points
//! for an external programmable supply. [`adapter::Converter`] consumes
//! verified source settings through [`charger::Pump`]. [`Controller`]
//! provides cached die temperature and a reverse supply GPIO.
//!
//! ## Who owns what
//!
//! The platform owns exclusive access to the I²C client, source negotiation,
//! external isolation, battery temperature and pack policy. It must keep
//! parallel charging paths interlocked and be able to cut power independently
//! of this bus. Call [`Controller::stop`] after a cancelled operation.
//!
//! ## Concurrency contract
//!
//! Serialize the worker with the IRQ bottom half. Interrupt flag reads
//! consume events. Service the converter on faults, disconnect and at
//! every control tick. No bus lock spans a sleep between transfers.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux ln8411_driver.c |
//! | --- | --- | --- |
//! | attach | `new` | probe |
//! | handoff | `start` | get_chip_info |
//! | reset | `start` | soft_reset |
//! | configure | `prepare` | preset_dcmode |
//! | start | `enable`, `reverse` | set_status_charging, enable_1_2_mode |
//! | run | `monitor`, `events`, `direct::Loop` | timer_work, irq_handler |
//! | stop | `stop` | set_status_disable_charging |
//! | recover | `start` | hw_init |
//!
//! ## Wiring it into a kernel
//!
//! Start with the external supply disconnected. Prepare the chosen input,
//! request the returned voltage and current from PPS or the wireless receiver,
//! wait for it to settle, then enable. Stop after taper or on a lost contract,
//! stale telemetry, cancellation or fault. For reverse operation, isolate
//! all inputs first. Reinitialize before changing direction.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "ln8411";
pub mod adapter;
pub mod ctrl;
pub mod direct;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Adc, Events, Mode, Ratio, Revision, Sample, Source, Status};
