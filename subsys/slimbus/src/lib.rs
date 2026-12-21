//! MIPI SLIMbus peripheral access and grouped channel control.
//!
//! ## Layers
//!
//! [`wire`] defines elemental and logical addresses and exact byte
//! slices in the value and information spaces. [`bus`] separates
//! peripheral operations from manager-specific message transport.
//! [`schedule`] computes a channel's requirements at a given root
//! frequency. [`stream`] coordinates several ports in one transaction.
//!
//! ## Who owns what
//!
//! One [`Manager`] per bus owns message scheduling, logical address
//! assignment and placement of data channels. The host reserves port
//! and channel numbers, manages the clock, and routes streams to other
//! bus users. Clients hold a [`Logical`] only across a single enumeration.
//!
//! ## Concurrency contract
//!
//! Keep exclusive access to the manager from the first channel change
//! through the matching reconfiguration. After an interrupted operation
//! recover the transport first, then stop that stream before modifying
//! other streams for the same owner.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Bus::resolve`] | slim_get_logical_addr |
//! | handoff | [`Client`] | slim_add_device |
//! | configure | [`Schedule::new`], [`Stream::new`] | slim_nextdefine_ch |
//! | start | [`Stream::start`] | slim_stream_prepare, slim_stream_enable |
//! | run | [`Bus::transfer`], [`Stream::pause`], [`Stream::resume`] | slim_do_transfer, slim_control_ch |
//! | stop | [`Stream::stop`] | slim_stream_disable, slim_stream_unprepare |
//! | recover | [`Stream::after_reset`], resolve again | slim_device_absent |
//!
//! ## Wiring it into a kernel
//!
//! Resolve each function by elemental address. Program the codec through
//! [`Client`] and configure the other endpoint before activating channels.
//! Shared channel numbers must agree with the other endpoint. A port
//! only carries samples after successful reconfiguration. Stop both
//! endpoints before unmapping data buffers.
//!
//! linux: `drivers/slimbus/{messaging,stream,slimbus}.c` and
//! `include/linux/slimbus.h`.
#![no_std]
#![forbid(unsafe_code)]
use hw::{Kind, error::BusError};

/// Diagnostic name.
pub const DEVICE: &str = "slimbus";
pub mod bus;
#[cfg(kani)]
mod proofs;
pub mod schedule;
pub mod stream;
pub mod wire;
pub use bus::{Bus, Client, Manager};
pub use schedule::{Aux, Data, Flow, Format, Framer, Schedule, Timing, Transport};
pub use stream::{Action, Command, Disconnect, Port, Route, State, Stream};
pub use wire::{Access, Element, Elemental, Logical, Operation, Space};

hw::errors! {
    /// Invalid caller input.
    pub enum Invalid {
        /// Reserved logical address.
        Address => "SLIMbus logical address",
        /// Offset outside the specified space.
        Range => "SLIMbus element range",
        /// Unsupported slice size or mismatched read and write lengths.
        Length => "SLIMbus element length",
        /// Malformed element or message code.
        Code => "SLIMbus message code",
        /// No root clock.
        Clock => "SLIMbus root frequency",
        /// Rate has no assigned presence code.
        Rate => "SLIMbus presence rate",
        /// Data length does not fit the channel.
        Width => "SLIMbus data length",
        /// Requested hard isochronous mode needs rounding.
        Timing => "inexact SLIMbus isochronous rate",
        /// Excess slot use or unrepresentable coefficient.
        Capacity => "SLIMbus bandwidth",
        /// Invalid port number or duplicate port or channel.
        Route => "SLIMbus route",
        /// Empty or too many channels.
        Count => "SLIMbus channel count",
        /// Operation not permitted from the current state.
        State => "SLIMbus stream state",
    }
    /// Transport error.
    pub enum Fault {
        /// Underlying adapter rejected a request.
        Adapter(Kind) => "SLIMbus adapter failed ({:?})",
    }
}

fn adapter(e: impl BusError) -> Error {
    match e.bus_kind() {
        Kind::Gone => Error::Gone,
        other => Fault::Adapter(other).into(),
    }
}
