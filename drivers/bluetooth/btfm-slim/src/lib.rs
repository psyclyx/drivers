//! Qualcomm WCN Bluetooth and FM SLIMbus peripheral.
//!
//! ## Layers
//!
//! [`wire`] binds DAI rates and shared channel maps to hardware ports.
//! [`regs`] describes the vendor interface function. [`access`] handles
//! enumeration and register transfers. [`ctrl`] configures each port
//! before associating it and activates complete channel groups.
//!
//! ## Who owns what
//!
//! The host supplies the actual elemental addresses, silicon variant,
//! shared channel numbers and a running [`slimbus::Manager`]. It owns
//! radio power, HCI setup, DSP endpoints, sample buffers and streaming
//! policy. This driver owns the peripheral ports, register writes,
//! stream reservations and channel state until close or stop.
//!
//! ## Concurrency contract
//!
//! Serialize all access through a single controller. A cancelled or
//! failed path transition retains the path and any possibly enabled
//! ports. Recover the transport, then close that path or stop everything
//! before starting another transition. Do not reuse addresses after
//! re-enumeration.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | btfm_slim_probe |
//! | configure | [`Controller::start`] | btfm_slim_hw_init |
//! | start | [`Controller::open`] | btfm_slim_dai_prepare |
//! | run | [`Controller::pause`], [`Controller::resume`] | slim_control_ch |
//! | power | [`Controller::suspend`], [`Controller::wake`] | slim_control_ch |
//! | release | [`Controller::close`] | btfm_slim_dai_shutdown |
//! | stop | [`Controller::stop`] | btfm_slim_hw_deinit |
//! | recover | [`Controller::after_reset`] | slim_device_absent |
//!
//! ## Wiring it into a kernel
//!
//! Start the radio, select the variant from the controller SoC ID and
//! obtain two function addresses. Start the SLIMbus manager and this
//! controller. Configure the DSP with [`Channels::for_dai`] and the
//! matching rate. Activate the desired DAI, then start sample transfer.
//! Quiesce the DSP before closing. Suspend the peripheral before gating
//! the manager. Wake it only if the corresponding reservations survived.
//!
//! linux: `drivers/bluetooth/{btfm_slim,btfm_slim_codec,btfm_slim_slave}.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Diagnostic device name.
pub const DEVICE: &str = "btfm-slim";
pub mod access;
pub mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod regs;
pub mod wire;
pub use access::{Binding, Interrupts, Revision};
pub use ctrl::{Config, Controller, Retries, State, Timeouts};
pub use wire::{Addresses, Channels, Dai, Params, Port, Variant};

hw::errors! {
    /// Enumeration waits.
    pub enum Wait{
        /// Ported generic device.
        Pgd=>"Bluetooth SLIMbus port address",
        /// Interface device.
        Ifd=>"Bluetooth SLIMbus interface address",
    }
    /// Caller or routing error.
    pub enum Invalid{
        /// Invalid or duplicate enumeration addresses.
        Address=>"Bluetooth SLIMbus address",
        /// Shared channel numbers must be distinct and at least 128.
        Channel=>"Bluetooth SLIMbus channel map",
        /// Unsupported DAI configuration.
        Format=>"Bluetooth SLIMbus sample format",
        /// Operation incompatible with controller or path state.
        State=>"Bluetooth SLIMbus state",
        /// Close a path after a partial transition.
        Pending=>"Bluetooth SLIMbus path requires cleanup",
        /// Invalid bound.
        Timing=>"Bluetooth SLIMbus timing",
        /// Register outside the vendor space.
        Register=>"Bluetooth SLIMbus register",
    }
    /// Peripheral and adapter faults.
    pub enum Fault{
        /// Register or manager request failed.
        Bus(hw::Kind)=>"Bluetooth SLIMbus request ({:?})",
        /// Interface and port device resolved to one address.
        Duplicate=>"Bluetooth SLIMbus logical address collision",
    }
}

fn bus_error(kind: hw::Kind) -> Error {
    match kind {
        hw::Kind::Gone => Error::Gone,
        other => Fault::Bus(other).into(),
    }
}
fn stream_error(error: slimbus::Error) -> Error {
    match error {
        slimbus::Error::Device(slimbus::Fault::Adapter(k)) => bus_error(k),
        e => bus_error(e.kind()),
    }
}
