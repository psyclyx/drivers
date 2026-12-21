//! Exynos USB dual-role PHY with eUSB2 and a shared Synopsys USB/DP PHY.
//!
//! ## Layers
//!
//! [`regs`] describes the six windows. [`wire`] computes dividers and
//! validates analogue settings. [`ctrl`] owns lifecycle, external votes,
//! and coordination of both PHYs. [`display`] controls DP in the shared
//! analogue block. [`wake`] handles remote wake assist. [`hsi`] sequences
//! the HSI0 supplies around power domain transitions.
//!
//! ## Who owns what
//!
//! [`Controller`] owns the six mappings, all Type-C crossbar and combo
//! PHY access, link reset, wake sequencing and its own resource votes.
//! The caller supplies any required SRAM words, per-port calibration,
//! the reference clock description and physical orientation. The caller
//! owns the rail providers, PMU isolation, clocks, the eUSB2 repeater
//! and IRQ routing.
//! The DWC3 and DisplayPort controllers have separate owners. Only the
//! four Gen2 LCSR words in the DWC3 window belong to this PHY.
//!
//! ## Concurrency contract
//!
//! Serialize power transitions and USB and DP requests. Keep the MMIO
//! windows live through the last operation. A dedicated wake IRQ may
//! use [`IrqHandle::capture`] while armed. Serialize the two HS vectors,
//! mask the lines before [`Controller::resume`] or [`Controller::stop`],
//! and drain pending snapshots on the owner. There is no DMA here.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates clocks and calibration without I/O |
//! | handoff / reset | [`Controller::start`] votes power and initializes the link and eUSB2 |
//! | configure | request PIPE at start or use [`Controller::enable_pipe`] later |
//! | running | USB, [`Controller::configure_dp`], [`Controller::activate_dp`], [`Controller::drive`], suspend and resume |
//! | stop | stop link consumers and call [`Controller::stop`] to release votes |
//! | recover | finish stop after a failed or interrupted sequence, then start again |
//!
//! ## Wiring it into a kernel
//!
//! Pass a bounded resource callback to implement [`Resource`] changes.
//! Activate the I²C repeater inside its vote. Enable the wake lines after
//! [`Controller::suspend`] succeeds. For DisplayPort, keep the source
//! clock on its oscillator during mode changes. Check PLL lock on the
//! source controller before switching its clock or starting training.
#![no_std]
#![forbid(unsafe_code)]
mod combo;
mod cr;
pub mod ctrl;
pub mod display;
pub mod error;
mod eusb;
pub mod hsi;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wake;
pub mod wire;

pub use ctrl::{Ack, Boot, Config, Controller, Mux, Resource, State, Timeouts, Windows, Word};
pub use display::Display;
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
use usb_pd::typec::Orientation;
pub use wake::{Capture, Irq, IrqHandle, Line, Wake, Wakeup};
pub use wire::{EusbTune, Reference, Revision, UsbTune};

/// Name for diagnostic and lifecycle events.
pub const DEVICE: &str = "exynos-usbdrd";
