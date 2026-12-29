//! # halos-qbt
//!
//! QBT fingerprint sideband signals and display touch reporting.
//! linux: fingerprint/qcom/qfs4008/qbt_handler.c and qbt_handler.h.
//!
//! ## Layers
//!
//! [`filter`] maps touch coordinates and tracks entry, motion and release.
//! [`Controller`] gates GPIO and firmware interrupts, updates INTR2 and
//! handles wake contacts. [`wire`] implements the host event ABI.
//!
//! ## Who owns what
//!
//! The caller owns the GPIO provider, interrupt routing, power management,
//! event queues and all biometric services. The driver holds one state per
//! touch slot plus the last output and direct-detection levels.
//!
//! ## Concurrency contract
//!
//! Serialize control and dispatch. Feed each trusted snapshot or synchronized
//! set of slot changes exactly once. Clear active contacts before switching
//! between the two sources.
//! GPIO and firmware events may be handled while suspended. Emit callbacks
//! must be nonblocking and must preserve ordering within each report.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | qbt_probe |
//! | Start | [`Controller::start`] | setup_fd_gpio_irq and setup_ipc_irq |
//! | Configure | [`Controller::configure`] | QBT_CONFIGURE_TOUCH_FD_V3 |
//! | Trigger | [`Controller::touch`] | qbt_touch_work_func |
//! | Type B report | [`Controller::updates`] | qbt_touch_report_event |
//! | Detect | [`Controller::sample`] | qbt_gpio_work_func |
//! | Suspend | [`Controller::suspend`] | qbt_suspend |
//! | Stop | [`Controller::stop`] | qbt_remove |
//!
//! ## Wiring it into a kernel
//!
//! Preconfigure the optional detector as an input and INTR2 as an inactive
//! output. Route [`IPC_TRIGGER`] and [`DETECT_TRIGGER`] through the platform
//! interrupt controller. Mirror the driver's [`Interrupts`] in the IRQ masks.
//! Forward verified wake coordinates to [`Controller::low_power`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qbt";
mod ctrl;
pub mod error;
pub mod filter;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{
    Config, Controller, DETECT_TRIGGER, IPC_TRIGGER, Interrupts, State, Timeouts, Wake,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported};
pub use filter::{Area, Point, Policy, Radius, Scale, Updates};
use hw::Instant;

/// QBT contact state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Phase {
    /// Finger released.
    Up = 0,
    /// Finger entered.
    Down = 1,
    /// Motion inside the release region.
    Move = 2,
}

/// Finger event source.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Origin {
    /// Physical detector, coordinates unavailable.
    Detector,
    /// Touch slot.
    Touch(u8),
    /// Wake contact.
    LowPower,
}

/// Reported contact or detector event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Finger {
    /// Host monotonic timestamp.
    pub time: Instant,
    /// Display coordinates, zero for the detector.
    pub point: Point,
    /// Source and optional slot.
    pub origin: Origin,
    /// Reported state.
    pub phase: Phase,
}

/// Firmware IRQ event code.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Firmware {
    /// Firmware down.
    Down = 1,
    /// Firmware up.
    Up = 2,
    /// IPC interrupt.
    Ipc = 3,
}
