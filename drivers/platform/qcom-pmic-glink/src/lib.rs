//! # halos-qcom-pmic-glink
//!
//! Client of the charger firmware that Qualcomm runs on the ADSP or
//! SoCCP, reached over the PMIC GLINK channels. Linux
//! `drivers/soc/qcom/{pmic_glink.c,pmic_glink_altmode.c}`,
//! `drivers/power/supply/qcom_battmgr.c`,
//! `drivers/usb/typec/ucsi/ucsi_glink.c`, Qualcomm `qti-glink-adc.c` and
//! `charger-ulog-glink.c`, and the Oplus extension in `oplus_hal_adsp.c`.
//!
//! ## Layers
//!
//! [`wire`] frames messages and [`props`] numbers the properties.
//! [`Controller`] is the only receiver of a channel. It matches each
//! response with its request and latches notifications of all services.
//! [`Client`] leases the channel for one request at a time and implements
//! [`ucsi::Mailbox`]. [`Charger`] checks setpoints of the ordinary buck
//! path. [`Session`] runs PPS and UFCS direct charging.
//!
//! ## Who owns what
//!
//! The kernel opens the GLINK channel and supplies receive storage. The
//! firmware owns the PMIC, the charge pump and the adapter PHY. The
//! caller owns charge curves, thermal policy and every limit. This crate
//! refuses setpoints above those limits and stops charging when a reading
//! leaves them, is missing or arrives late.
//!
//! ## Concurrency contract
//!
//! One owner serializes the controller. A dropped or timed-out
//! request leaves a reply owed. The same request then fails with
//! [`Fault::Unsynchronised`] until that reply arrives or the channel gets a
//! new generation, because a late value cannot be told from a new one. A dropped [`Session`] future leaves the phase
//! [`Phase::Unknown`], and only [`Session::end`] is accepted then. Run
//! [`Session::check`] from a timer that cannot be starved: the firmware
//! keeps the last setpoint while the host sleeps.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | pmic_glink_probe |
//! | start | [`Controller::start`], [`Client::enable_notifications`], [`Client::enable_altmode`] | pmic_glink_rpmsg_probe, client pdr_notify |
//! | run | [`Controller::pump`], [`Client`] | pmic_glink_rpmsg_callback, pmic_glink_send |
//! | stop | [`Controller::stop`] | pmic_glink_rpmsg_remove |
//! | recover | [`Controller::lost`], [`Controller::start`] | pmic_glink_state_notify_clients |
//!
//! ## Wiring it into a kernel
//!
//! Create one controller for the router channel and one for the logs
//! channel. After the channel opens call `start` and subscribe to
//! notifications. On each receive interrupt call `pump` until it is idle,
//! then hand UCSI work to [`ucsi::Opm::poll`], alternate mode notices to
//! the display and battery notices to [`Charger::service`]. When the
//! remote processor restarts call `lost`, cut the charge input by
//! hardware means, and end any session after the next start.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-pmic-glink";
mod charge;
pub mod error;
pub mod events;
mod fast;
mod link;
mod pending;
#[cfg(kani)]
mod proofs;
pub mod props;
mod protect;
mod services;
pub mod wire;
pub use charge::{ChargeLimits, Charger, Serviced, Snapshot};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use events::{AltNotice, Notifications, VoocEvent, VoocStatus};
pub use fast::{FastLimits, OFFERS, Offer, Output, Phase, Protocol, Session};
pub use link::{Client, Controller, PORTS, Role, State, Step, Timeouts};
pub use props::{Property, Set};
pub use protect::{CellVoltage, MAX_CELL_UV, Protection, Telemetry, Trip};
pub use services::{AdcChannel, Conversion};
pub use wire::{MAX_LOG_MESSAGE, MAX_MESSAGE};
