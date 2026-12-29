//! # halos-qcom-tsens
//!
//! Qualcomm TSENS version 2 digital temperature monitors.
//!
//! ## Layers
//!
//! [`wire`] converts signed temperatures and combines redundant reads.
//! [`Controller`] owns one SROT and TM window pair. [`irq`] splits
//! masking and acknowledgment from reporting and stale-event rearming.
//! [`recovery`] coordinates firmware reinitialization.
//!
//! ## Who owns what
//!
//! Firmware calibrates and enables sensors and sets critical thresholds.
//! The platform routes upper/lower, critical and zero-crossing interrupts.
//! The driver discovers the sensor mask and manages programmable trips.
//! All temperatures are in millidegrees Celsius.
//!
//! ## Concurrency contract
//!
//! Serialize programming and IRQ drain on each controller. The IRQ
//! handle is independent of the async sampling path. Quiesce interrupts
//! on every member of a reset group for firmware recovery. Retire IRQ
//! handles before reset or handback and acquire new handles afterward.
//! Service captured events before reprogramming the same sensor.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | tsens_tm_probe |
//! | handoff | `start` | tsens2xxx_hw_init |
//! | configure | `set_trips`, `arm_critical` | tsens2xxx_set_trip_temp, tsens_tm_activate_trip_type |
//! | sample | `sample`, `zero` | tsens2xxx_get_temp, tsens_2xxx_get_zeroc_status |
//! | read only | `Reader` | the same, without a hand-off |
//! | interrupt | `take_irq`, `on_irq` | tsens_tm_irq_thread, tsens_tm_critical_irq_thread |
//! | recover | `recover` | qcom_scm_tsens_reinit |
//! | resume | `resume` | tsens_reinit in qcom/tsens.c |
//! | stop | `stop` | return interrupt settings to firmware |
//!
//! ## Wiring it into a kernel
//!
//! After a first-round timeout, use [`recover`] when the firmware
//! supports the workaround. Pass all affected instances, then resample
//! the enabled sensors and zero-crossing status. Report a watchdog
//! alarm to the platform even if no trip is pending. Bind an individual
//! input to a thermal consumer with [`Controller::thermometer`].
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod irq;
#[cfg(kani)]
mod proofs;
pub mod recovery;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Detected, Reader, State, Thermometer, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Events, Irq, IrqHandle};
pub use recovery::{Recovery, recover};
pub use wire::{Peak, Quality, Sample, Trips, Version, Zero};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-tsens";
