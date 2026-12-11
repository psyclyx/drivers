//! Configuration: bounds and the `btusb` module parameters.
//!
//! A USB class driver has no PCI identity: the binding comes from the USB
//! ids ([`crate::quirks::match_interface`] keyed on `idVendor`,
//! `idProduct`, the device and interface class triples), so there is no
//! `Config::for_pci`; [`Config::LINUX`] carries Linux's values.

use core::time::Duration;

use crate::quirks::Params;

/// Every bounded wait, with Linux's values.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Timeouts {
    /// The control transfer carrying an HCI command (Linux's command URB
    /// is asynchronous and bounded by `HCI_CMD_TIMEOUT`, 2 s).
    pub command: Duration,
    /// A vendor control request (`USB_CTRL_GET_TIMEOUT`/`SET`, 5 s).
    pub vendor: Duration,
    /// Cancelling the endpoints at close (`usb_kill_anchored_urbs`; one
    /// `USB_CTRL_SET_TIMEOUT` here).
    pub cancel: Duration,
}

impl Timeouts {
    /// Linux's values.
    pub const LINUX: Self = Self {
        command: Duration::from_secs(2),
        vendor: Duration::from_secs(5),
        cancel: Duration::from_secs(5),
    };
}

impl Default for Timeouts {
    fn default() -> Self {
        Self::LINUX
    }
}

/// Caller-supplied configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config {
    /// Bounds.
    pub timeouts: Timeouts,
    /// Module parameters.
    pub params: Params,
}

impl Config {
    /// Linux's defaults.
    pub const LINUX: Self = Self {
        timeouts: Timeouts::LINUX,
        params: Params::LINUX,
    };
}

impl Default for Config {
    fn default() -> Self {
        Self::LINUX
    }
}
