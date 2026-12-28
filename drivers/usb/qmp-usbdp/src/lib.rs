//! Qualcomm QMP v3 USB 3 and DisplayPort combo PHY, and the USB half of
//! the SM8850's.
//!
//! ## Layers
//!
//! [`regs`] provides one map from the DP common block to the DP PHY.
//! [`layout`] places the USB PCS of each version.
//! [`wire`] encodes routing, USB wake behaviour, DP clocks and training
//! levels. [`ctrl`] owns shared votes and the USB PCS. [`dp`] adds AUX,
//! link rate and TX drive control on that same owner.
//!
//! ## Who owns what
//!
//! [`Controller`] owns one MMIO window and the state of each power vote.
//! A caller-owned async resource callback controls the external rails,
//! resets and clocks. The USB and DP link controllers keep their own rings,
//! interrupts and link negotiation. No payload enters this PHY.
//!
//! ## Concurrency contract
//!
//! Serialize both clients' PHY operations. [`Mode::UsbDp`] keeps the USB
//! link running while the DP owner trains. [`Mode::ExternalDp`] attaches
//! USB to an already active shared PHY without taking over the DP block.
//! A wake routed outside the PHY while clocks are gated must resume the
//! controller before its PCS registers are accessible. An [`IrqHandle`]
//! is for an ungated PCS only.
//!
//! ## Lifecycle
//!
//! | Stage | Operation |
//! |---|---|
//! | attach | [`Controller::new`] validates caller writes |
//! | handoff | choose [`Mode`] and [`Orientation`] with the Type-C owner |
//! | reset | [`Controller::start`] votes resources and pulses resets |
//! | configure | common routing, USB tuning and/or DP AUX |
//! | start / stop | USB PCS start is part of `start`. Use [`Controller::start_dp`], [`Controller::stop_dp`] and [`Controller::stop`] |
//! | recover | [`Controller::stop`] and start again after quiescing both links |
//!
//! ## Wiring it into a kernel
//!
//! Translate [`Resource`] into bounded platform operations. For USB with
//! the vendor combo behaviour select [`Mode::UsbCombo`]. For DP-only mode
//! reserve all four lanes and leave USB 2 on its separate PHY. The DP
//! controller programs DPCD and sends training patterns. Pass each lane's
//! request to [`Controller::train`]. Quiesce the affected clients before
//! rerouting the connector.
#![no_std]
#![forbid(unsafe_code)]

pub mod ctrl;
pub mod dp;
pub mod error;
pub mod layout;
#[cfg(kani)]
mod proofs;
pub mod regs;
mod tuning;
pub mod wire;
pub use ctrl::{Config, Controller, Irq, IrqHandle, Resource, State, Timeouts, UsbProgram};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use layout::Layout;
pub use wire::{Clocks, Drive, Level, Link, Mode, Orientation, Rate, Route, Wake, Write};

/// Device name in diagnostic events.
pub const DEVICE: &str = "qmp-usbdp";
