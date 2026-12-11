//! Everything that can go wrong while binding, as data. (Once bound, the
//! transport reports through [`pure_bt_hci::XportError`] and the HCI core
//! through [`pure_bt_hci::Error`].)

use core::fmt;

use pure_hw::Timeout;
use pure_usb::TransferError;

use crate::quirks::Decline;

/// A binding or setup failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What was being waited for.
        waiting_for: Wait,
        /// The bound.
        timeout: Timeout,
    },
    /// The device or host controller is gone.
    ControllerGone,
    /// A USB transfer failed.
    Transfer {
        /// The error.
        error: TransferError,
        /// During what.
        during: Wait,
    },
    /// The caller passed something unusable.
    Invalid(Invalid),
    /// The device is not one this driver binds, or lacks what it needs.
    Unsupported(Unsupported),
    /// The HCI core failed during a setup hook.
    Hci(pure_bt_hci::Error),
}

/// What a wait or transfer was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A vendor control request (`btusb_qca_send_vendor_req`).
    VendorRequest,
    /// SET_INTERFACE on the SCO interface.
    SetInterface,
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::VendorRequest => f.write_str("a vendor request"),
            Self::SetInterface => f.write_str("SET_INTERFACE"),
        }
    }
}

/// Arguments rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A DMA buffer is too small.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// No such SCO altsetting.
    Altsetting(u8),
}

/// What the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// `btusb_probe` declines it.
    Declined(Decline),
    /// The `ATH3012` firmware check declines it (`ath3k` owns it).
    Ath3012Firmware,
    /// The interface lacks the interrupt or bulk endpoints.
    Endpoints,
    /// No SCO interface.
    Isoc,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Self::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Self::Unsupported(e)
    }
}

impl From<pure_bt_hci::Error> for Error {
    fn from(e: pure_bt_hci::Error) -> Self {
        Self::Hci(e)
    }
}

impl Error {
    pub(crate) fn transfer(during: Wait, e: TransferError) -> Self {
        match e {
            TransferError::Disconnected | TransferError::ControllerGone => Self::ControllerGone,
            TransferError::Timeout(t) => Self::Timeout {
                waiting_for: during,
                timeout: t,
            },
            error => Self::Transfer { error, during },
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "btusb: waiting for {waiting_for}: {timeout}"),
            Self::ControllerGone => f.write_str("btusb: device gone"),
            Self::Transfer { error, during } => write!(f, "btusb: {during}: {error:?}"),
            Self::Invalid(i) => write!(f, "btusb: invalid {i:?}"),
            Self::Unsupported(u) => write!(f, "btusb: unsupported {u:?}"),
            Self::Hci(e) => write!(f, "btusb: {e}"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's [`Error`].
pub type Result<T, E = Error> = core::result::Result<T, E>;
