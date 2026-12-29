//! # halos-soundwire
//!
//! MIPI SoundWire register access, peripheral identities, stream
//! schedules and banked data ports. Follows Linux `drivers/soundwire`
//! and `include/linux/soundwire`.
//!
//! ## Layers
//!
//! [`wire`] describes identities, numbers and register addresses.
//! [`route`] resolves link-local channel groups.
//! [`stream`] validates frame geometry and port schedules.
//! [`bus`] defines the shared adapter and peripheral interfaces.
//!
//! ## Who owns what
//!
//! The caller owns one [`Manager`] per link and can bind several
//! [`Client`]s to it. Adapt the device numbers after enumeration changes.
//! The caller also owns bandwidth allocation, port routing and the
//! power dependencies of the link.
//!
//! ## Concurrency contract
//!
//! Serialize transfers, bank changes and IRQ service using the mutable
//! controller borrow. Access a paged peripheral through [`Address`] when
//! selecting registers above the unpaged range.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Id`], [`Number`] | sdw_get_slave_id |
//! | handoff | [`Client`] | sdw_slave_add |
//! | configure | [`Schedule::new`] | sdw_stream_add_master |
//! | start | [`Manager::configure`] | sdw_prepare_stream, sdw_enable_stream |
//! | run | [`Bus::read`], [`Bus::write`] | sdw_read, sdw_write |
//! | stop | replace the schedule | sdw_disable_stream |
//! | recover | reset link, bind again | sdw_handle_slave_status |
//!
//! ## Wiring it into a kernel
//!
//! The manager resets and enumerates the wire. Associate the returned
//! device numbers with the peripheral drivers. Call [`Manager::configure`]
//! with the complete desired set of enabled channels, including those
//! that other users still need. Process [`Alert`]s on a worker with
//! exclusive access to the manager.
#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]
/// Diagnostic name.
pub const DEVICE: &str = "soundwire";
pub mod bus;
#[cfg(kani)]
mod proofs;
pub mod route;
pub mod stream;
pub mod wire;
pub use bus::{Bus, BusError, Client, Manager};
pub use route::{Mapping, Request};
pub use stream::{
    Direction, Endpoint, Frame, Horizontal, Invalid, Path, Protocol, Schedule, Timing,
};
pub use wire::{Address, Alert, Bank, Id, Number, Port, Status};
