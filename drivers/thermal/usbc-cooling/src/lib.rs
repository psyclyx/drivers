//! Thermal isolation and unplug qualification for USB Type-C.
//!
//! ## Layers
//!
//! A host cooling vote or [`Trip`] applied to a cached [`thermal::Zones`]
//! reading drives [`Controller`]. [`charger::Gate`] controls the charger
//! inhibit, CC toggling, data path, inlet switch and cable detector.
//!
//! ## Who owns what
//!
//! The caller provides intervals, temperature thresholds and contacts,
//! arbitrates competing power users and schedules the returned deadlines.
//! The driver owns a single thermal inhibit, its cooldown and statistics.
//! A released thermal inhibit must respect other reasons to stay gated.
//!
//! ## Concurrency contract
//!
//! Route thermal, connector and alarm notifications to one worker. Latch
//! each positive cable indication, including transients between alarms,
//! with [`Controller::connected`]. Service a new hot vote immediately,
//! including during unloaded detection. Re-read the current thermal vote
//! every time the worker runs. No IRQ performs a bus transaction.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new`, `start` | usb_cdev_probe |
//! | notify | `connected` | usb_connected_notifier |
//! | service | `step` | usb_set_cur_state, usb_cdev_work |
//! | resume | `step` | unplug_alarm_handler, resume_usb |
//! | recover | `recover` | suspend_usb |
//! | stop | `stop` | usb_cdev_remove |
//!
//! ## Wiring it into a kernel
//!
//! Bind a gate verified open or isolated and adopt it using [`Handoff`].
//! Supply alarms on a monotonic clock that runs through system suspend.
//! Power and data remain isolated throughout detection. After a failed
//! or cancelled transaction, keep the charger inhibited and run
//! [`Controller::recover`] before allowing any further release attempt.
//! Stop leaves the connector isolated.
//!
//! linux: `drivers/usb/typec/tcpm/google/usbc_cooling_dev.c`.
#![no_std]
#![forbid(unsafe_code)]
mod ctrl;
#[cfg(kani)]
mod proofs;
mod timing;
pub use ctrl::{Controller, Handoff, State, Update};
pub use timing::{Demand, Intervals, Stats, Trip};
/// Device diagnostic name.
pub const DEVICE: &str = "usbc-cooling";
hw::errors! {
    /// Configuration or state error.
    pub enum Invalid {
        /// Nonpositive or unrepresentable device timing.
        Intervals=>"unplug qualification intervals",
        /// Reset temperature must be below the trip point.
        Trip=>"temperature hysteresis",
        /// Not started or a previous transaction needs recovery.
        State=>"cooling device state",
    }
    /// Connector or clock failure.
    pub enum Fault{
        /// Charger or port controls could not confirm the operation.
        Gate(hw::Kind)=>"USB gate ({:?})",
        /// A new deadline would overflow the monotonic clock.
        Clock=>"deadline outside clock range",
    }
}
