//! # halos-google-usf
//!
//! Google USF sensor client for numbered AoC channels.
//! linux: aoc/aoc_channel_dev.c. Protocol references and confidence in README.
//!
//! ## Layers
//!
//! [`wire`] covers framing and [`sample`] decodes compact batches.
//! [`Command`] builds service requests. [`Controller`] serializes changes,
//! matches replies and delivers [`Notice`] callbacks on one [`ipc::Packet`].
//!
//! ## Who owns what
//!
//! The integration lends a channel port and [`Buffers`]. It owns hub
//! bring-up, scripts, calibration policy and wake routing. Keep subscription
//! tokens and controller instance numbers distinct across live channels.
//! The driver retains incomplete requests and confirmed reporter identities.
//!
//! ## Concurrency contract
//!
//! Serialize operations on each controller. Only one host command is
//! pending at a time. Drain both physical queues for non-wake delivery.
//! Callbacks borrow the packet only during dispatch and must not reenter.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | Attach | [`Controller::new`] | create host client |
//! | Start | [`Controller::start`] | aocc_open |
//! | Request | [`Controller::begin`] | submit USF request |
//! | Dispatch | [`Controller::advance`] | aocc_read and aocc_write |
//! | Collect | [`Controller::complete`] | process response |
//! | Stop | [`Controller::stop`] | before aocc_release |
//! | Reset | [`Controller::after_reset`] | AoC service restart |
//!
//! ## Wiring it into a kernel
//!
//! Open a USF logical channel, resolve [`uuid::SENSORS`] through
//! [`Command::Lookup`], then list and inspect descriptors before starting
//! reporters. Pump the channel from the receive interrupt path. Asynchronous
//! transactions can use [`Controller::execute`] and [`Controller::finish`].
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "google-usf";
mod command;
mod ctrl;
mod dispatch;
mod display;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod registry;
pub mod sample;
mod sensor;
pub mod wire;
pub use aoc_command::Lane;
pub use binary32::Binary32;
pub use command::{Answer, Command, List, Script, Uuid, uuid};
pub use ctrl::{Buffers, Config, Controller, Publication, State, Step, Timeouts};
pub use dispatch::{MAX_DEPTH, Notice, Slot, Subscription};
pub use display::{DisplayInfo, DisplayState};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use sample::{Accuracy, ClockPair, Compact, Sample, kind};
pub use sensor::{Activity, ActivityState, Mode, Sampling, Sensor, SensorInfo};
