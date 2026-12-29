//! # halos-qcom-cooling
//!
//! Qualcomm RPM temperature bands, regulator floor votes and CPU isolation.
//!
//! ## Layers
//!
//! [Temperature] uses the [rpm::Rpm] active context. [Rail] uses a
//! [regulator::Standby] slot with a separate bus. [isolation] gives a
//! hotplug worker the state transitions for one CPU.
//!
//! ## Who owns what
//!
//! Bind one [Controller] per firmware resource or regulator client.
//! Select ordinary or floor levels at the provider and supply the
//! level table in platform order. The caller owns all trip policy
//! and CPU scheduling.
//!
//! ## Concurrency contract
//!
//! Run firmware and regulator changes in a serialized worker. The
//! underlying transport owns response deadlines. After an interrupted
//! change, recover the transport and provider before [Controller::restore].
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | Controller::new | rpm_smd_cdev_probe, reg_cdev_probe |
//! | start | Controller::start | initial cold band |
//! | run | thermal::Cooling::cool | rpm_smd_set_cur_state, reg_set_cur_state |
//! | hotplug | isolation::Cpu | cpu_isolate_hp_online, cpu_isolate_hp_offline |
//! | stop | Controller::stop | rpm_smd_cdev_remove, withdraw rail slot |
//!
//! ## Wiring it into a kernel
//!
//! Use a direct RPM bus for temperature and [thermal::Connection]
//! for each rail. State zero requests a normal temperature or clears
//! the enable while retaining the configured standby level. The
//! controller withdraws the rail slot completely on stop.
#![no_std]
#![forbid(unsafe_code)]
pub mod ctrl;
pub mod error;
pub mod isolation;
#[cfg(kani)]
mod proofs;
pub mod target;
pub use ctrl::{Controller, State};
pub use error::{Error, Fault, Invalid, Result};
pub use target::{Band, Config, Rail, Target, Temperature};
/// Diagnostic name.
pub const DEVICE: &str = "qcom-cooling";
