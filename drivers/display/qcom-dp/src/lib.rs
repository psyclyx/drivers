//! # halos-qcom-dp
//!
//! DisplayPort source of the Snapdragon 8 Elite Gen 5 (SM8850, "canoe") with
//! the display half of its version 8 USB combo PHY and 3 nm PLL.
//! linux: display-drivers/msm/dp.
//!
//! ## Layers
//!
//! [`phy`] starts the PLL and lanes. [`aux`] carries DPCD and EDID.
//! [`training`] finds a working main link. [`video`] connects one stream,
//! for which [mod@unit] computes the division into transfer units.
//!
//! ## Who owns what
//!
//! The driver owns the register windows [`regs::DP`] and [`regs::PHY`].
//! The caller owns clocks, supplies, the AUX switch and the Type-C state,
//! and fulfills each [`Request`] before it returns. The display engine
//! owns the raster and pixels.
//!
//! ## Concurrency contract
//!
//! One operation at a time. The driver polls, so the interrupt of the
//! controller stays masked in the MDSS interrupt controller. A dropped
//! future leaves a state from which only [`Controller::stop`] continues.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | dp_display_probe |
//! | reset | [`Controller::start`] | dp_display_host_init, dp_aux_init |
//! | configure | [`Controller::probe`], [`Controller::read_edid`], [`Controller::train`] | dp_panel_read_sink_caps, dp_ctrl_on |
//! | start | [`Controller::start_video`] | dp_ctrl_stream_on |
//! | stop | [`Controller::stop_video`], [`Controller::stop`] | dp_ctrl_stream_off, dp_ctrl_off |
//! | recover | [`Controller::maintain`], [`Controller::release_removed`] | dp_ctrl_link_maintenance |
//!
//! ## Wiring it into a kernel
//!
//! When USB Power Delivery reports a configured DisplayPort alternate mode,
//! build [`Config::canoe`] with the pin assignment and orientation, start,
//! probe, read the EDID and train. Choose a mode that fits
//! [`Training::link`], call [`Controller::start_video`], then start the
//! display engine interface. On an attention message call
//! [`Controller::maintain`]. On unplug stop.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-dp";
pub mod aux;
pub mod ctrl;
pub mod error;
pub mod phy;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod training;
pub mod unit;
pub mod video;
pub use aux::AuxFault;
pub use ctrl::{Config, Controller, Hotplug, Request, State, Timeouts, Trouble};
pub use dp::{Drive, Lanes, Link, Pattern, Rate, Sink, Status, alt::Pin};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use phy::{Levels, exclusive, vco_div_khz};
pub use training::{Capabilities, Training};
pub use unit::{Blend, Unit};
pub use video::{Depth, Stream, Video};
