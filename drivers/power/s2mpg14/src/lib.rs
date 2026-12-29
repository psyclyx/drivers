//! # halos-s2mpg14
//!
//! Samsung S2MPG14 and S2MPG15 power management ICs on a banked
//! bus. The caller supplies one bus per PMIC. Its address selects a
//! register bank within that chip.
//!
//! ## Layers
//!
//! [`ctrl`] owns probe, power history and interrupt masking. [`irq`]
//! handles VGPIO, key transitions, thermal and overcurrent sources.
//! [`supply`] controls regulators, [`pins`] implements GPIO access,
//! [`calendar`] owns the RTC, retained flags and reset timers. [`meter`] handles
//! power and current. [`odpm`] accounts for rail energy across suspend
//! and [`ntc`] supports external thermistors.
//!
//! ## Who owns what
//!
//! The platform owns the transport and the rails, watchdogs, ADC
//! routing and trip points it delegates. Leave firmware settings alone
//! unless explicitly taking ownership. Supply and reset changes can
//! affect the processor running this driver.
//!
//! ## Concurrency contract
//!
//! The hard IRQ calls [`irq::take`] with the parent bits it owns and
//! schedules work. Serialize each chip's worker, including the complete
//! read-to-clear sequence, against all other calls on that bus. A failed
//! read may already have cleared the affected bank. Drain again after
//! recovery. Treat a cancelled write as having potentially reached the IC.
//! [`State::Thermistors`] blocks further sampling until
//! [`Controller::recover_ntc`], stop, or reinitialization. The worker
//! using [`Controller::watch_ntc`] owns both warnings on that input.
//! Arrange fresh samples while [`ntc::Watch::needs_poll`] holds.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | s2mpg14_i2c_probe, s2mpg15_i2c_probe |
//! | handoff | `start` | s2mpg14_irq_init, s2mpg15_notifier_init |
//! | configure | `set_mode`, `pin`, `configure_meter` | regulator, GPIO, powermeter |
//! | start | `set_interrupts`, `alarm_irq_enable` | irq_bus_sync_unlock, s2m_rtc_set_alarm_enable |
//! | run | `events`, `time`, `accumulate` | irq_thread, rtc_read_time, meter |
//! | stop | `stop` | restore inherited interrupt masks |
//! | recover | `recover_ntc`, `start` | restore ODPM, re-identify and reapply the interrupt map |
//!
//! ## Wiring it into a kernel
//!
//! Use separate ACPM transport instances. Device discovery supplies the
//! variant, optional expected CHIPID byte and desired unmasked causes.
//! Set a reduced interrupt set for suspend. Restore the runtime set at
//! resume and drain pending sources before rearming the parent.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "s2mpg14";
pub mod calendar;
pub mod ctrl;
pub mod error;
pub mod irq;
pub mod meter;
pub mod ntc;
pub mod odpm;
pub mod pins;
#[cfg(kani)]
mod proofs;
pub mod supply;
pub use ctrl::{Chip, Config, Controller, History, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use i2c::{Addr, Client};
pub use irq::Events;
pub use supply::{Mode, Rail};
/// Register banks on one PMIC transport.
pub mod bank {
    use super::{Addr, Client};
    /// Common control.
    pub const TOP: Client = Client::new(Addr::new(0));
    /// Power and regulators.
    pub const PM: Client = Client::new(Addr::new(1));
    /// Main RTC.
    pub const RTC: Client = Client::new(Addr::new(2));
    /// Meter and secondary temperature sensors.
    pub const METER: Client = Client::new(Addr::new(0x0a));
    /// Pin control.
    pub const GPIO: Client = Client::new(Addr::new(0x0c));
}
