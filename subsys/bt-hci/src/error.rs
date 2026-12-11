//! Everything that can go wrong, as data.
//!
//! Linux returns an `-errno` or the controller's HCI status to whoever
//! called `__hci_cmd_sync_status`; the same outcomes are variants here:
//! a missed bound is [`Error::Timeout`], a vanished transport
//! [`Error::Gone`], and what the controller (or the transport) reported
//! is [`Error::Device`] with a [`Fault`].

use crate::transport::XportError;
use crate::wire::{EncodeError, Opcode};

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// A command credit: the controller kept `Num_HCI_Command_Packets`
        /// at zero (`HCI_NCMD_TIMEOUT`, "Controller not accepting commands
        /// anymore"). Linux injects a hardware error; call
        /// [`Control::recover`](crate::Control::recover).
        CommandCredit => "a command credit (ncmd stuck at 0)",
        /// The Command Complete/Status of this command (`HCI_CMD_TIMEOUT`,
        /// "command 0x%4.4x tx timeout"). The credit has been restored
        /// (`hci_cmd_timeout`), so the next command can be sent.
        Command(Opcode) => "the completion of command {}",
        /// The event that ends this command (Connection Complete for
        /// Create Connection, ..): the `HCI_EV_*` code, or the LE subevent
        /// with `HCI_EV_LE_META`.
        Event { opcode: Opcode, event: u8 } => "event {event:#04x} after command {opcode}",
        /// The end of an LE scan window ([`Control::le_scan`](crate::Control::le_scan)):
        /// its expiry is how the scan ends, not a failure.
        ScanWindow => "the end of the scan window",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A command did not encode.
        Encode(EncodeError) => "command did not encode: {}",
        /// A caller buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// The controller is not up (call [`init`](crate::Control::init)
        /// first), or is already up; or quirks were detected after init.
        State => "not in a state for this",
        /// An inquiry longer than 60 s (`hci_inquiry`: `ir.length > 60`).
        InquiryLength(u8) => "inquiry length {} above 60",
        /// No connection with this handle.
        Handle(u16) => "no connection with handle {:#06x}",
    }
    /// What the controller or this driver does not offer.
    pub enum Unsupported {
        /// The controller is unconfigured (`HCI_QUIRK_RAW_DEVICE`, an
        /// invalid address, external configuration): only the basic reads
        /// ran (`-EOPNOTSUPP` from `hci_inquiry`).
        Unconfigured => "an unconfigured controller",
        /// No BR/EDR (`LMP_NO_BREDR`, or BR/EDR disabled on the host).
        Bredr => "BR/EDR",
        /// No LE (or LE not enabled on the host).
        Le => "LE",
    }
    /// What the controller or the transport reported.
    pub enum Fault {
        /// The controller answered with a non-zero HCI status (or Linux's
        /// own `HCI_ERROR_INVALID_PARAMETERS` for an unusable buffer size).
        Status { opcode: Opcode, status: u8 } => "command {opcode} failed with status {status:#04x}",
        /// The controller sent a Hardware Error event while the driver
        /// waited (`hci_hardware_error_evt`); Linux closes and reopens the
        /// device (`hci_error_reset`): call
        /// [`Control::recover`](crate::Control::recover).
        Hardware { code: u8 } => "hardware error {code:#04x}",
        /// An answer too short to decode.
        Malformed { opcode: Opcode } => "malformed reply to {opcode}",
        /// The transport failed (other than the device vanishing, which is
        /// [`Error::Gone`]).
        Transport(XportError) => "transport: {}",
    }
}

impl From<EncodeError> for Error {
    fn from(e: EncodeError) -> Self {
        Invalid::Encode(e).into()
    }
}

impl From<XportError> for Error {
    fn from(e: XportError) -> Self {
        match e {
            XportError::Gone => Error::Gone,
            e => Fault::Transport(e).into(),
        }
    }
}

/// `Error::Device(Fault::Status { .. })`, the most common construction.
#[must_use]
pub const fn status(opcode: Opcode, status: u8) -> Error {
    Error::Device(Fault::Status { opcode, status })
}
