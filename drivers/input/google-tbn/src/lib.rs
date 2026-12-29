//! # halos-google-tbn
//!
//! Shared touch bus ownership. The application processor and a sensor
//! hub arbitrate the controller through an AoC service or two GPIOs.
//! linux: touch/common/touch_bus_negotiator.c and aoc/aoc_tbn_service_dev.c.
//!
//! ## Layers
//!
//! The [`wire`] module owns packed commands and wake events. [`Link`]
//! adapts an IPC packet service or [`Pins`]. [`Controller`] combines the
//! requests of up to 32 registered users into one physical transition.
//! [`panel::Handoff`] sequences the host IRQ, power, device commands
//! and arbitration through [`touch::power`]. [`lptw::Watcher`] tracks
//! a low-power wake contact through the first resumed frames.
//!
//! ## Who owns what
//!
//! The caller owns power, pin directions, the mailbox and touch hardware.
//! Complete all transfers, sleep the controller and release its IRQ before
//! the last user yields the bus. Ensure the peer is no longer active before
//! driving chip select on resume.
//!
//! ## Concurrency contract
//!
//! Serialize registration and handshakes. Keep one controller per bus.
//! [`Controller::access`] ties the permitted bus borrow to that controller
//! so no owner change can start while a transfer is using the bus.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | tbn_probe |
//! | Register | [`Controller::register`] | register_tbn |
//! | Boot handoff | [`Controller::handoff`] | register_tbn |
//! | Acquire | [`Demand::Acquire`] | tbn_request_bus_with_result |
//! | Release | [`Demand::Release`] | tbn_release_bus |
//! | Reset | [`Demand::Replay`] | tbn_aoc_reset_work |
//! | Stop | [`Controller::stop`] | tbn_remove |
//!
//! ## Wiring it into a kernel
//!
//! Bind the AoC queue named by [`SERVICE`] or pass GPIO lines with their
//! electrical polarities. Use [`Controller::change`] in a worker or
//! [`Controller::begin`] and [`Controller::step`] in a state machine.
//! For a complete panel, bind the controller to [`panel::Handoff`] and
//! implement [`touch::power::Panel`] and [`touch::power::Platform`].
//! Service gestures and resets on both sides of the ownership switch.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "google-tbn";
#[cfg(kani)]
mod proofs;

mod ctrl;
pub mod error;
mod link;
pub mod lptw;
pub mod panel;
pub mod wire;
pub use ctrl::{Config, Controller, Demand, Grant, State, Step, Timeouts, User};
pub use error::{Error, Fault, Invalid, Result, Wait};
pub use link::{Link, Pins};
pub use wire::{Event, Gesture, Owner, Request, Response, SERVICE};
