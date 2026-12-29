//! # halos-btfm-swr
//!
//! The Bluetooth and FM audio ports of Qualcomm WCN radios that sit on a
//! SoundWire link, as WCN786x does.
//!
//! ## Layers
//!
//! [`wire`] holds identities, ports, formats and link rates. [`ctrl`]
//! resets the peripheral, and adds and removes its streams in the link
//! schedule through [`soundwire::Manager`].
//!
//! ## Who owns what
//!
//! The host supplies a powered radio, a running manager, the channel map
//! of the manager and the transport timing. It owns HCI, the codec
//! choice, the DSP side and the sample buffers. This driver owns the
//! peripheral's reset and the record of its open streams.
//!
//! ## Concurrency contract
//!
//! One worker owns the controller and lends it the manager. The
//! peripheral re-enumerates after its reset, so the host must serve
//! the manager's attach events between [`Controller::reset`] and
//! [`Controller::bind`]. A dropped or failed schedule change leaves
//! [`Controller::pending`] set. Close that stream or stop.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | btfm_swr_probe |
//! | reset | [`Controller::reset`] | btfm_swr_hw_init |
//! | configure | [`Controller::bind`] | swr_get_logical_dev_num |
//! | run | [`Controller::open`] | btfm_swr_enable_port |
//! | release | [`Controller::close`] | btfm_swr_disable_port |
//! | stop | [`Controller::stop`] | btfm_swr_dai_shutdown |
//! | recover | [`Controller::detached`] | none |
//!
//! ## Wiring it into a kernel
//!
//! Power the radio and pick [`Variant::for_soc`]. Reset, serve the
//! manager, then bind the new number. For each change build the complete
//! request set with [`Controller::requests`], resolve and time it into a
//! [`soundwire::Schedule`], and hand that to `open` or `close`. Start the
//! DSP after `open` and stop it before `close`.
//!
//! linux: vendor `qcom/opensource/bt-kernel/soundwire/btfm_swr*.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Diagnostic name.
pub const DEVICE: &str = "btfm-swr";

pub mod ctrl;
#[cfg(kani)]
mod proofs;
pub mod wire;

pub use ctrl::{Change, Config, Controller, State};
pub use wire::{Codec, Dai, Params, Variant};

hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// The expected identity never appeared at the given number.
        Attach => "Bluetooth SoundWire identity",
    }
    /// Caller errors.
    pub enum Invalid {
        /// Wrong stage for the operation.
        State => "Bluetooth SoundWire state",
        /// Rate or channel count outside the port's capabilities.
        Format => "Bluetooth SoundWire format",
        /// The stream is already open, or is not open.
        Stream => "Bluetooth SoundWire stream",
        /// The schedule does not carry exactly the requested streams.
        Schedule => "Bluetooth SoundWire schedule",
        /// An interrupted change must be closed first.
        Pending => "Bluetooth SoundWire stream requires cleanup",
        /// The logical number was reassigned.
        Stale => "Bluetooth SoundWire number",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// This radio has no such port.
        Port => "Bluetooth SoundWire port",
    }
    /// Link faults.
    pub enum Fault {
        /// Register or schedule request failed.
        Bus(hw::Kind) => "Bluetooth SoundWire request ({:?})",
        /// Another device answers at this number.
        Identity => "Bluetooth SoundWire device identity",
    }
}
