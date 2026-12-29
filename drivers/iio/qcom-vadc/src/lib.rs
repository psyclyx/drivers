//! # halos-qcom-vadc
//!
//! Qualcomm SPMI PMIC ADC5, ADC5 charger channels, ADC7, threshold
//! monitors TM5 and TM7, and the ADC5 Gen3 and Gen4 mailbox.
//!
//! ## Layers
//!
//! [`wire`] validates channel parameters and packs fields. [`ctrl`]
//! runs single conversions. [`scale`] converts ADC codes to physical
//! units and [`monitor`] programs independent comparator slots.
//! [`mailbox`] does both jobs on ADC5 Gen3 and Gen4, whose requests go
//! through shared memory pages.
//!
//! ## Who owns what
//!
//! Each peripheral owns its SPMI page. The caller supplies the ADC
//! generation, channel routing, clocks, dividers and sensor calibration.
//! Serialize access to each block, including firmware-owned channels.
//!
//! ## Concurrency contract
//!
//! Bus work runs in a worker, including threshold interrupts. Mask the
//! parent while handling a snapshot. Use a single owner for a TM bank,
//! including TM5's shared conversion and interval settings.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | `new` | adc5_probe |
//! | configure | `start` | adc5_get_dt_channel_data, adc_tm5_init |
//! | start | `read`, `Monitor::arm` | adc5_configure, adc_tm7_configure |
//! | run | `Monitor::take_irq` | adc_tm5_handler, adc_tm7_handler |
//! | stop | `Monitor::disable`, `stop` | disable_chan_meas |
//! | recover | re-establish the block, `start` | probe after reset |
//!
//! ## Wiring it into a kernel
//!
//! Call [`Controller::start`] before conversions. For a threshold
//! monitor supply the hardware slot, interval and ordered bounds in
//! raw ADC codes, or use [`Monitor::arm_thermal`] and [`ntc::Scale::event`]
//! for NTCG104EF104. Re-arm after processing events.
#![no_std]
#![forbid(unsafe_code)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-vadc";
/// Prescaled channels on the calibrated ADC interface.
pub mod channel;
pub mod ctrl;
pub mod error;
pub mod mailbox;
pub mod monitor;
pub mod ntc;
#[cfg(kani)]
mod proofs;
pub mod scale;
pub mod wire;
pub use ctrl::{Config, Controller, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use mailbox::Mailbox;
pub use monitor::{Irq, Monitor, Timers, Window};
pub use wire::{Calibration, Channel, Generation, Revision, Sampling};
