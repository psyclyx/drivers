//! # halos-qcom-qmi-thermal
//!
//! Temperature and mitigation services on Qualcomm remote processors.
//! The driver enumerates sensors and cooling devices, reads temperatures,
//! programs high and low trips, votes on cooling and reports level changes.
//!
//! ## Layers
//!
//! [`Controller`] uses [`ipc::qmi::Channel`] over a connected packet
//! endpoint. The wire format is in [`qmi::thermal`]. [`binary32`] converts
//! Celsius to integer millidegrees without floating-point instructions.
//!
//! ## Who owns what
//!
//! The host discovers QRTR service instances and supplies packet and
//! device storage, policy, trip thresholds and cooling levels. The
//! controller tracks one service and one active command.
//!
//! ## Concurrency contract
//!
//! Keep one controller per connected endpoint. Hold exclusive access
//! during an operation. Continue [`Controller::step`] from the receive
//! dispatcher when idle. Temperature indications and registration replies
//! can arrive in either order. Timed-out and cancelled waits retain the
//! in-flight request. Resume through [`Controller::finish`].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qmi_handle_init |
//! | Enumerate | [`Controller::start`] | verify_devices_and_register |
//! | Read | [`Command::Read`] | qmi_sensor_read |
//! | Set trips | [`Command::Trip`] | qmi_sensor_set_trips |
//! | Vote | [`Command::Cool`] | qmi_set_cur_state |
//! | Receive | [`Controller::step`] | qmi_ts_ind_cb |
//! | Unbind | [`Controller::release`] and [`Controller::stop`] | qmi_handle_release |
//!
//! ## Wiring it into a kernel
//!
//! Resolve service [`Service::Sensor`] or [`Service::Cooling`] on the
//! desired remote, with [`Service::version`]. SM8850 has
//! [`Service::SensorV2`] in place of the first. Use the discovered names as thermal-zone and cooling
//! device keys. Save any desired [`Profile`] values before resetting a
//! connection. On remote shutdown invalidate callbacks, call
//! [`Controller::disconnect`], reconnect and enumerate again. Resolve
//! profiles by name before replay. Linux references are
//! drivers/thermal/qcom/qmi_sensors.c, qmi_sensors_v2.c and qmi_cooling.c.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-qmi-thermal";
mod ctrl;
mod device;
pub mod error;
#[cfg(kani)]
mod proofs;
pub use ctrl::{Controller, Event, Outcome};
pub use device::{Command, Device, Levels, Limits, Name, Notice, Profile, Reading, Thermal, Trip};
pub use error::{Error, Fault, Invalid, Result, Wait};
use hw::{
    Bound,
    time::{ms, us},
};
pub use qmi::thermal::{Service, VERSION, cooling::Action, sensor::Cause};
/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Ready to discover a service.
    Attached,
    /// A device inventory is available.
    Online,
    /// Inconsistent or disconnected endpoint.
    Failed,
    /// Released or forcibly disconnected.
    Stopped,
}
hw::staged! {
    State {
        Attached => Attached,
        Online => Running,
        Failed => Failed,
        Stopped => Stopped,
    }
}
/// Endpoint settings.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Deadline for each command and any solicited report.
    pub timeout: Bound,
    /// Allow a current indication without the echoed sequence.
    pub unnumbered: bool,
}

impl Config {
    /// Linux QMI_TS_RESP_TOUT and QMI_TMD_RESP_TOUT.
    pub const LINUX: Self = Self {
        timeout: Bound::new(ms(100), us(100)),
        unnumbered: true,
    };
}
