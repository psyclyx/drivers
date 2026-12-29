//! # halos-qcom-bcl
//!
//! Qualcomm PMIC5 battery current limiter and its revision 5.
//!
//! ## Layers
//!
//! [`wire`] contains signed current, ADC voltage, comparator and
//! threshold conversions. [`Controller`] services one SPMI page.
//! [`v5::Monitor`] does so for digital revision 5 of the SM8850 PMICs.
//! [`soc::Monitor`] tracks the separate battery depletion trip.
//!
//! ## Who owns what
//!
//! Firmware sets the voltage trips and may disable voltage sampling.
//! The platform supplies the page, per-chip calibration and interrupt
//! routing. The driver changes only the monitor enable and the two
//! requested current thresholds.
//!
//! ## Concurrency contract
//!
//! Serialize operations per page. Mask the corresponding SPMI lines
//! while replacing trips. Use the arbiter's IRQ handle and pass the
//! delivered bits to [`Controller::on_irq`] in a worker. After an
//! interrupted update recover the bus, then call `restore`.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | bcl_get_devicetree_data |
//! | handoff | `start` | bcl_configure_bcl_peripheral, bcl_vbat_init |
//! | configure | `set_limit`, `set_limits` | bcl_set_ibat |
//! | sample | `sample`, `measure`, `voltage_trips` | bcl_read_ibat, bcl_read_vbat_tz, bcl_get_vbat_trip |
//! | event | `on_irq` | bcl_handle_irq |
//! | stop | `stop` | release monitor and return thresholds |
//!
//! ## Wiring it into a kernel
//!
//! Use [`Scale::PMIC5`] for the ordinary shifted comparator format.
//! Override the range from the local NVMEM field if supplied. Readings
//! and thresholds use milliamperes and millivolts. Firmware owns battery
//! policy and the relationship between the three level IRQs and limits.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod input;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod soc;
pub mod v5;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Event, Reading, Snapshot, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use input::{Input, Level, Measurement, VoltageTrip};
pub use wire::{CurrentTrip, Limits, Range, Scale, VoltageTrips};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-bcl";
