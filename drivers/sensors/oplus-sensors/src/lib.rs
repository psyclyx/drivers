//! # halos-oplus-sensors
//!
//! Oplus Sensor Subsystem Controller shared-memory formats.
//! linux: drivers/soc/oplus/sensor/oplus_sensor_devinfo.c,
//! oplus_sensor_feedback/sensor_feedback.c and oplus_ssc_interact.
//!
//! ## Layers
//!
//! [`layout`] writes physical and virtual sensor tables, [`feedback`]
//! reads firmware event lists and [`panel`] encodes display changes.
//! [`sm8850`] has the later form of all three.
//! [`Controller`] implements publication, receipt and RPMh snapshots.
//!
//! ## Who owns what
//!
//! The caller allocates SMEM items, owns their lifetimes and provides
//! all physical wiring, calibration and algorithm selections. The driver
//! checks capacities and orders access through [`hw::DmaBuffer`].
//!
//! ## Concurrency contract
//!
//! Publish the table only while the sensor processor cannot read it.
//! Serialize changes. On notification the caller retains ownership of the
//! feedback item until copying finishes. The notification carries the count.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | prepare client |
//! | Publish | [`Controller::start`] | oplus_devinfo_probe |
//! | Feedback | [`Controller::receive`] | read_data_from_share_mem |
//! | Residency | [`Controller::master`] | oplus_subsystem_sleeptime |
//! | Stop | [`Controller::stop`] | oplus_devinfo_remove |
//!
//! ## Wiring it into a kernel
//!
//! Provide an SMEM global item view of [`layout::ITEM`] at startup and
//! [`feedback::ITEM`] for feedback notifications. For RPMh measurements,
//! select the correct SMEM partition and item using [`rpmh_stats::item`].
//! Keep shared storage live until the remote releases it.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "oplus-sensors";
mod ctrl;
pub mod error;
pub mod feedback;
pub mod layout;
pub mod panel;
#[cfg(kani)]
mod proofs;
pub mod sm8850;
pub use ctrl::{Config, Controller, Notification, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
