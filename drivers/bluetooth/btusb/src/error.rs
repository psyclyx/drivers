//! Everything that can go wrong while binding, as data. (Once bound, the
//! transport reports through [`bt_hci::XportError`] and the HCI core
//! through [`bt_hci::Error`].)

use usb::TransferError;

use crate::quirks::Decline;

hw::errors! {
    /// What a wait or transfer was for.
    pub enum Wait {
        /// A vendor control request (`btusb_qca_send_vendor_req`).
        VendorRequest => "a vendor request",
        /// SET_INTERFACE on the SCO interface.
        SetInterface => "SET_INTERFACE",
        /// Cancelling an endpoint's transfers (`usb_kill_anchored_urbs`).
        Cancel => "cancelling transfers",
        /// Submitting a receive transfer (`btusb_submit_bulk_urb`).
        SubmitRx => "submitting a receive transfer",
    }
    /// Arguments rejected.
    pub enum Invalid {
        /// A DMA buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// No such SCO altsetting.
        Altsetting(u8) => "no SCO altsetting {}",
    }
    /// What the device does not offer.
    pub enum Unsupported {
        /// `btusb_probe` declines it.
        Declined(Decline) => "btusb_probe declines it: {}",
        /// The `ATH3012` firmware check declines it (`ath3k` owns it).
        Ath3012Firmware => "ATH3012 firmware that ath3k must patch",
        /// The interface lacks the interrupt or bulk endpoints.
        Endpoints => "an interface without its interrupt and bulk endpoints",
        /// No SCO interface.
        Isoc => "SCO without an isochronous interface",
    }
    /// What the device or the HCI core reported.
    pub enum Fault {
        /// A USB transfer failed.
        Transfer { error: TransferError, during: Wait } => "{during}: {error}",
        /// The HCI core failed during a setup hook.
        Hci(bt_hci::Error) => "HCI: {}",
    }
}

/// An HCI core failure during a setup hook, as this crate's error (a
/// vanished device stays [`Error::Gone`]).
#[must_use]
pub const fn from_hci(e: bt_hci::Error) -> Error {
    match e {
        bt_hci::Error::Gone => Error::Gone,
        e => Error::Device(Fault::Hci(e)),
    }
}

/// A USB transfer failure during `during`: the device gone, a timeout, or
/// the transfer's status.
pub(crate) const fn transfer(during: Wait, e: TransferError) -> Error {
    match e {
        TransferError::Disconnected | TransferError::ControllerGone => Error::Gone,
        TransferError::Timeout(t) => Error::Timeout {
            waiting_for: during,
            timeout: t,
        },
        error => Error::Device(Fault::Transfer { error, during }),
    }
}
