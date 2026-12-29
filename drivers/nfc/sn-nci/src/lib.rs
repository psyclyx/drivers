//! # halos-sn-nci
//!
//! NXP SN1xx, SN220 and SN300 NFC controllers over I²C, with power, cold
//! reset and reset protection of the embedded secure element (eSE) that
//! shares the package.
//!
//! ## Layers
//!
//! [`nci`] frames packets. [`chip`] decodes versions and the download
//! mode queries. [`Io`] lends the bus, the lines and scratch memory for
//! one operation. [`Controller`] owns VEN, the lifecycle and the packet
//! exchange, and [`element`] the rules for the secure element.
//!
//! ## Who owns what
//!
//! VEN powers both the NFC controller and the element, so one
//! [`Controller`] counts both users. The host supplies the adapter, pin
//! mux, the interrupt route, the supply and clock request wiring, the
//! NCI stack above and any firmware image.
//!
//! ## Concurrency contract
//!
//! One worker owns every operation. Data-ready is a level: mask the
//! interrupt in the handler, wake the worker, call
//! [`Controller::receive`] until it returns none, then unmask. A dropped
//! or failed transfer leaves [`Controller::must_reset`] set, and only a
//! VEN cycle clears it.
//!
//! ## Lifecycle
//!
//! | Stage | API | Linux |
//! | --- | --- | --- |
//! | attach | [`Controller::new`] | nfc_i2c_dev_probe |
//! | reset | [`Controller::power_on`], [`Controller::reset`] | nfc_ioctl_power_states |
//! | configure | [`Controller::identify`] | nfcc_hw_check |
//! | start | [`Controller::start`] | CORE_RESET and CORE_INIT |
//! | run | [`Controller::send`], [`Controller::receive`], [`Controller::command`] | i2c_write, i2c_read |
//! | update | [`Controller::download`], [`Controller::write_raw`], [`Controller::read_raw`] | NFC_FW_DWL_VEN_TOGGLE |
//! | element | [`Controller::element_on`], [`Controller::element_reset`], [`Controller::element_protect`] | nfc_ese_pwr, ese_cold_reset_ioctl |
//! | stop | [`Controller::power_off`], [`Controller::enter_secure`] | nfc_dynamic_protection_ioctl |
//!
//! ## Wiring it into a kernel
//!
//! Configure the lines and create [`Config`]. Call `power_on`, then
//! `identify` once. `start` negotiates NCI and returns the limits for the
//! NCI stack. After an error check `must_reset`, call `reset` and start
//! again.
//!
//! linux: vendor `nxp/opensource/driver/nfc/{common,common_nxp,i2c_drv,ese_cold_reset}.c`.
#![no_std]
#![forbid(unsafe_code)]

/// Diagnostic name.
pub const DEVICE: &str = "sn-nci";
/// Address of the SN controllers on every published board.
pub const ADDRESS: i2c::Addr = i2c::Addr::new(0x28);
/// Storage for one complete NCI packet.
pub type Buffer = [u8; nci::MAX_PACKET];

pub mod chip;
pub mod ctrl;
pub mod element;
mod port;
#[cfg(kani)]
mod proofs;

pub use chip::{Chip, Firmware, Identity, Version};
pub use ctrl::{Config, Controller, Pins, Retries, State, Timeouts};
pub use element::Origin;
pub use port::Io;

hw::errors! {
    /// Wait labels.
    pub enum Wait {
        /// Answer to an NCI command.
        Response => "NCI response",
        /// Version report after a reset.
        Reset => "NCI reset notification",
        /// Rest of a packet whose header has arrived.
        Body => "NCI packet body",
        /// Answer in download mode.
        Download => "NXP download response",
        /// Answer to a secure element command.
        Element => "eSE command response",
        /// Leaving identification.
        Unwind => "SN mode restore",
    }
    /// Caller errors.
    pub enum Invalid {
        /// Wrong stage for the operation.
        State => "SN controller state",
        /// Only the trusted world may use the controller now.
        Secure => "NFC held by the secure zone",
        /// VEN cannot fall while the secure element is in use.
        Element => "secure element in use",
        /// An interrupted transfer needs a VEN cycle first.
        Interrupted => "interrupted NFC transfer",
        /// Not an outbound NCI packet, or an oversized raw frame.
        Packet => "outbound NFC frame",
        /// Reset protection belongs to another origin.
        Protected => "eSE reset protection held by another origin",
    }
    /// Unsupported hardware.
    pub enum Unsupported {
        /// Unknown ROM and major firmware version.
        Chip(u8, u8) => "NXP chip ROM {:#04x} firmware {:#04x}",
        /// SN1xx needs a download request line.
        Download => "download request line",
        /// Unknown NCI version.
        Version(u8) => "NCI version {:#x}",
    }
    /// Device and provider faults.
    pub enum Fault {
        /// Line access.
        Gpio(hw::Kind) => "NFC line ({:?})",
        /// I2C adapter.
        Bus(i2c::ErrorKind) => "NFC I2C ({:?})",
        /// Malformed or unexpected packet.
        Response => "unexpected NFC response",
        /// NCI framing.
        Wire(nci::Error) => "NCI ({:?})",
        /// Nonzero NCI status.
        Status(u8) => "NCI status {:#x}",
        /// The controller reset itself.
        Reset => "unexpected NFC controller reset",
    }
}
