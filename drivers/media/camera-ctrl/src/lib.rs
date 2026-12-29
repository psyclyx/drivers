//! # halos-camera-ctrl
//!
//! Camera control transactions for sensors, focus actuators, optical
//! stabilization, calibration storage and time-of-flight peripherals.
//!
//! ## Layers
//!
//! [`power`] applies independent regulator, clock and GPIO sequences.
//! [`wire`] validates register access and encodes variable-width words.
//! [`transport`] supplies I²C repeated starts and SPI command phases.
//! [`ctrl`] owns one target, progress and cleanup for interrupted
//! operations. [`frame`], [`calibration`] and [`actuator`] provide
//! per-frame updates, gated page reads and voice coil control. [`sensor`]
//! implements chip identification, mode loading, exposure and calibration.
//! [`vl53l8`] identifies SPI range sensors and reads ULD result frames.
//! [`lc898128`] controls the optical stabilization DSP. The exclusive
//! [`actuator::sem1215`] service accepts caller-supplied application data.
//! [`sem1217`] runs a stabilizer of the same family on its own.
//!
//! ## Who owns what
//!
//! The caller supplies a working adapter, power and reset descriptions,
//! register tables, output buffers, staging space and external sync.
//! [`Controller`] holds the address and verified identity. A
//! [`FrameQueue`] stores borrowed programs in a fixed number of slots.
//! No host register mapping, DMA or IRQ is needed by these targets.
//!
//! ## Concurrency contract
//!
//! Use one owner per target, including all page aliases. Serialize gate
//! writes through release and read-modify-write sequences. Dispatch
//! frame updates from a worker after a frame event or arm a hardware
//! sequencer with [`Sensor::update_batch`]. Do not call async
//! bus methods from a hard interrupt. After cancellation recover the
//! adapter before calling
//! [`Controller::stop`] to release pending holds and stop streaming.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | camera_io_init |
//! | power | [`power::Ports::start`], [`power::Ports::stop`] | cam_sensor_core_power_up, cam_sensor_util_power_down |
//! | reset | [`Sensor::after_reset`] | first I²C and stream settling intervals |
//! | probe | [`Controller::start`] | cam_sensor_match_id |
//! | setup | [`Controller::execute`] | cam_sensor_apply_settings, lwis_io_entry |
//! | stream | [`Controller::stream_on`], [`Controller::apply_frame`] | sensor stream and update packets |
//! | sequence | [`Controller::apply_batch`], [`Sensor::update_batch`] | cam_cci_data_queue |
//! | read | [`Controller::read_pages`] | cam_eeprom_read_memory |
//! | focus | [`Actuator::move_to`] | cam_actuator_apply_settings |
//! | stabilize | [`lc898128::Controller::apply`] | OisEna, RtnCen, SetRecPreview |
//! | calibrate | [`sem1217::Controller::calibrate`] | SEM1217S_Gyro_offset_cal |
//! | range | [`vl53l8::Controller::read`] | lwis_spi_read, vl53l8cx_get_ranging_data |
//! | stop | [`Controller::stop`] | stream-off and release |
//!
//! ## Wiring it into a kernel
//!
//! Choose [`Config`] with an [`i2c::Addr`] or [`spi::Client`]. Supply
//! the target's word widths, identity rule if any and per-message
//! payload limits. Apply power, start, run initialization commands and
//! use typed gate writes to control streaming. Release holds and power
//! down in load-safe order. No firmware or platform topology is included.

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

/// Diagnostic device name.
pub const DEVICE: &str = "camera-ctrl";

pub mod actuator;
pub mod calibration;
pub mod ctrl;
pub mod error;
pub mod frame;
mod io;
pub mod lc898128;
pub mod power;
#[cfg(kani)]
mod proofs;
mod sem;
pub mod sem1217;
pub mod sensor;
pub mod transport;
pub mod vl53l8;
pub mod wire;

pub use actuator::{Actuator, Motor};
pub use calibration::Page;
pub use ctrl::{Buffers, Config, Controller, Progress, State};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Vocab, Wait};
pub use frame::{Frame, FrameQueue};
pub use sensor::{Chip, Sensor};
pub use transport::{Bus, Target};
pub use wire::{Addressing, Command, Gate, Identity, Need, Poll, Register, Width, Write};
