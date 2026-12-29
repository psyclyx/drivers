//! # halos-qpnp
//!
//! Qualcomm SPMI PMIC peripherals for the PM6350, PM7250B, PM6150L and PMK8350,
//! and for the PMICs of SM8850 phones.
//!
//! ## Layers
//!
//! [`ctrl`] handles PON keys and [`input`] their edge reports, [`pins`] handles GPIOs and analog pin routing, [`clock`]
//! the PMK8350 RTC and alarm, [`vibrator`] the PM7250B LDO, and
//! [`monitor`] the temperature stages and SDAM windows. [`alarm`] tracks
//! PMIC thermal thresholds, sampling and stage changes, [`stages`] the
//! alarms with a threshold per stage. [`ident`] reads the die identity,
//! [`voltage`] the voltage adjustment record for the next boot, and
//! [`restart`] stores why the phone restarts.
//! [`wire`] packs
//! register fields. Each block owns a page address and borrows [`spmi::Spmi`].
//!
//! ## Who owns what
//!
//! Obtain the slave ID and page from the parent and child reg properties.
//! Each peripheral has a separate owner. RTC writes require the explicit
//! allow-set-time property. Respect the motor's board voltage limit.
//!
//! ## Concurrency contract
//!
//! All bus access runs in a worker. The arbiter acknowledges its PIC
//! in hard IRQ context and its peripheral latch after servicing the
//! device. Serialize SPMI and long-lived operations in the caller.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `Pin::probe` | qpnp_pon_probe, pmic_gpio_populate |
//! | configure | `Controller::start`, `Pin::configure`, `Pin::apply` | set pulls, debounce and mux |
//! | input | `reporter`, `Reporter::dispatch` | qpnp_pon_get_dbc, qpnp_pon_input_dispatch |
//! | run | `keys`, `Clock::time`, `Vibrator::start` | PON RT_STS, pm8xxx_rtc_read_time, LDO enable |
//! | sample | `TempAlarm::start`, `sample`, `sample_adc` | qpnp_tm_init, qpnp_tm_get_temp |
//! | set alarm | `Clock::set_alarm`, `Clock::alarm_irq_enable` | pm8xxx_rtc_set_alarm, pm8xxx_rtc_alarm_irq_enable |
//! | recover clock | `Clock::needs_time`, `Clock::set_time` | pm8xxx_rtc_set_time |
//! | stop | `stop`, `Clock::ack` | disable motor, clear alarm |
//! | recover | drain the bus, stop the LDO and reinitialize affected pages | |
//!
//! ## Wiring it into a kernel
//!
//! Program PON and GPIO inputs before enabling both edges. Assign
//! input codes in the caller. Arm an independent timer for the instant returned by [`Vibrator::start`]. Run
//! [`Vibrator::stop`] on expiry, cancellation and suspend.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qpnp";
pub mod alarm;
pub mod clock;
pub mod ctrl;
pub mod error;
pub mod ident;
pub mod input;
pub mod monitor;
pub mod pins;
#[cfg(kani)]
mod proofs;
pub mod restart;
pub mod stages;
pub mod vibrator;
pub mod voltage;
pub mod wire;
pub use alarm::TempAlarm;
pub use clock::{Alarm, Clock};
pub use ctrl::{Config, Controller, Keys, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use pins::Pin;
pub use stages::StageAlarm;
pub use vibrator::Vibrator;
