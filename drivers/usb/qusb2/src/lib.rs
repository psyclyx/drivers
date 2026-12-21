//! Qualcomm QUSB2 v2 USB 2.0 UTMI transceiver.
//!
//! ## Layers
//!
//! [`regs`] maps the v2 port and PLL. [`wire`] decodes trim fuses and
//! selects line-change polarity. [`ctrl`] sequences power, calibration,
//! charge detection, suspend and resume.
//!
//! ## Who owns what
//!
//! The PHY owner keeps a [`Controller`] and its borrowed tuning programs.
//! An asynchronous resource callback owns regulator and clock votes and
//! reset lines. The caller supplies the current [`Inputs`] before each
//! cold start. No global provider, firmware parser or DMA is required.
//!
//! ## Concurrency contract
//!
//! Serialize changes to the PHY, including the charger and embedded USB
//! debugger (EUD) handoff. The D+/D− comparators drive external wake lines.
//! Their interrupt controller owns acknowledgement. Send the wake to the
//! PHY owner to resume and clear the detector enables.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] checks programs without I/O |
//! | handoff | [`Controller::keep_eud`] holds rails for a live debugger |
//! | reset | [`Controller::enable_dpdm`] or [`Controller::start`] |
//! | configure | [`Controller::start`] writes trims and waits for PLL ready |
//! | start / stop | [`Controller::suspend`], [`Controller::resume`], [`Controller::stop`] |
//! | recover | retry [`Controller::stop`] to release any remaining votes, then start |
//!
//! ## Wiring it into a kernel
//!
//! Map the v2 PHY window and translate [`Resource`] into the matching
//! platform control. Supply the caller's PHY tuning writes in hardware
//! order. Hold the UTMI consumer quiescent while changing role. For a
//! disconnected cable stop the PHY. For bus suspend use the actual
//! signalling speed to select the wake polarity.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod error;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;

pub use ctrl::{Config, Controller, Inputs, Resource, Role, State, Timeouts};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use wire::{Line, Trim, Write};

/// Device name in diagnostic events.
pub const DEVICE: &str = "qusb2";
