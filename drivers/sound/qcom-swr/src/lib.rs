//! # halos-qcom-swr
//!
//! Qualcomm SWRM SoundWire manager for LPASS codec macros.
//! The primary and secondary FIFO layouts share one controller.
//!
//! ## Layers
//!
//! [`wire`] handles frame timing, channels and command words.
//! [`mapping`] resolves caller-supplied channel and timing tables.
//! [`regs`] describes the AHB register map. [`ctrl`] brings up the
//! manager. [`fifo`], [`ports`] and [`irq`] handle control transfers,
//! stream schedules and interrupt delivery.
//!
//! ## Who owns what
//!
//! The caller owns the MMIO windows, power, pin configuration,
//! clocks and routing. [`Controller`] holds command state and up to
//! `N` simultaneously active peripheral ports. It implements
//! [`soundwire::Bus`] and [`soundwire::Manager`].
//!
//! ## Concurrency contract
//!
//! Serialize control operations through the mutable controller.
//! Use the independent [`IrqHandle`] for interrupt entry. Return its
//! snapshot to [`Controller::on_irq`] on the owner. Only asynchronous
//! events are acknowledged by the handle. The controller consumes
//! command status and bank completions.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | swrm_probe |
//! | handoff | [`Controller::handoff`] | swrm_master_init |
//! | reset | [`Controller::reset`] | swrm_runtime_resume |
//! | configure | [`Controller::start`] | swrm_master_init |
//! | start | [`Controller::configure`] | swrm_slvdev_datapath_control |
//! | run | [`soundwire::Bus`], [`Controller::on_irq`] | swrm_read, swrm_write |
//! | stop | [`Controller::stop`] | swrm_runtime_suspend |
//! | recover | [`Controller::recover`] | swrm_runtime_resume |
//!
//! ## Wiring it into a kernel
//!
//! Enable the LPASS and macro clocks, deassert reset and select the
//! active pins. Hand off the optional hardware clock gate. Start the
//! manager, discover peripheral IDs and enable their SCP interrupt
//! masks. Pass the entire active routing schedule on each bank switch.
//! Remove every path before entering clock stop or releasing clocks.
//! Reset and rebind after an interrupted transfer or a failed switch.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "qcom-swr";
mod assignment;
pub mod ctrl;
pub mod error;
pub mod fifo;
pub mod irq;
pub mod mapping;
pub mod ports;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{Config, Controller, Cpu, Detected, Retries, State, Timeouts, Version};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use irq::{Changes, Irq, IrqHandle, Peripheral};
pub use mapping::{DeviceTiming, Layout, PortTiming, Table};
pub use wire::Clock;
