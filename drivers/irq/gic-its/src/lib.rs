//! # halos-gic-its
//!
//! The interrupt translation service (ITS) of an Arm `GICv3`. A device
//! writes the number of an event to one register, and the ITS turns device
//! and event into a locality-specific interrupt (LPI) for one CPU. This is
//! how PCIe message-signalled interrupts arrive without a line each.
//!
//! ## Layers
//!
//! [`wire`] has the commands and the table registers as plain values.
//! [`Its`] owns the queue and the tables of one ITS. [`Properties`] and
//! [`Lpis`] are the redistributor side: which LPIs are enabled, and where
//! pending ones are kept.
//!
//! ## Who owns what
//!
//! | Value | Context |
//! |---|---|
//! | [`Its`] | control, one command at a time under a lock |
//! | [`Device`], [`Event`] | the client whose interrupts they are |
//! | [`Properties`] | one per system, under a lock |
//! | [`Lpis`] | the CPU of that redistributor |
//!
//! ## Concurrency contract
//!
//! Nothing here runs per interrupt: `halos-gic` acknowledges an LPI like any
//! other interrupt and gives its number. All methods are control path. A
//! dropped future leaves its commands in the queue and the [`Device`] or
//! [`Event`] marked as possibly in use, so that no memory comes back which
//! the ITS may still read.
//!
//! ## Lifecycle
//!
//! | State | Entered by |
//! |---|---|
//! | [`State::New`] | [`Its::new`] |
//! | [`State::Quiet`] | [`Its::probe`], [`Its::stop`] |
//! | [`State::Running`] | [`Its::start`], [`Its::resume`] |
//! | [`State::Suspended`] | [`Its::suspend`] |
//! | [`State::Failed`] | a start or resume that did not finish |
//!
//! ## Wiring it into a kernel
//!
//! Bring the distributor and the redistributors up with `halos-gic`. Make
//! one [`Properties`] table and call [`Lpis::enable`] on each CPU. Then
//! [`Its::probe`] says which tables to allocate, [`Its::start`] takes them,
//! and [`Its::map_collection`] adds each CPU. For a device, make a
//! [`Device`] with its translation table, [`Its::map_device`] it, and give
//! [`Its::map_event`] an [`Event`] per vector. [`Its::message`] is what to
//! program into the MSI capability.
#![no_std]
#![forbid(unsafe_code)]
#[cfg(test)]
extern crate std;

/// Name in logs and events.
pub const DEVICE: &str = "gic-its";
mod ctrl;
pub mod error;
mod lpi;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use ctrl::{
    Buffers, Config, Device, Event, Its, Message, Needs, Place, State, Table, Target, Timeouts,
};
pub use error::{Error, Fault, Invalid, Result, Unsupported, Wait};
pub use lpi::{FIRST_LPI, Lpis, Properties};
