//! Everything that can go wrong, as data.
//!
//! Linux returns an `-errno` or the controller's HCI status to whoever
//! called `__hci_cmd_sync_status`; the same outcomes are variants here.

use core::fmt;

use pure_hw::Timeout;

use crate::transport::XportError;
use crate::wire::{EncodeError, Opcode};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed (`-ETIMEDOUT`). After a command timeout the
    /// command credit has been restored (`hci_cmd_timeout`), so the next
    /// command can be sent.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The transport reports the device gone (`-ENODEV`).
    ControllerGone,
    /// The transport failed otherwise.
    Transport(XportError),
    /// The controller answered with a non-zero HCI status (or Linux's
    /// own `HCI_ERROR_INVALID_PARAMETERS` for an unusable buffer size).
    Status {
        /// The command.
        opcode: Opcode,
        /// The status.
        status: u8,
    },
    /// The controller sent a Hardware Error event while the driver waited
    /// (`hci_hardware_error_evt`); Linux closes and reopens the device
    /// (`hci_error_reset`): call [`Controller::recover`](crate::Controller::recover).
    HardwareError {
        /// The vendor code.
        code: u8,
    },
    /// An answer too short to decode.
    Malformed {
        /// The command it answered.
        opcode: Opcode,
    },
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The controller or this driver does not offer it.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A command credit: the controller kept `Num_HCI_Command_Packets` at
    /// zero (`HCI_NCMD_TIMEOUT`, "Controller not accepting commands
    /// anymore"). Linux injects a hardware error; call
    /// [`Controller::recover`](crate::Controller::recover).
    CommandCredit,
    /// The Command Complete/Status of this command (`HCI_CMD_TIMEOUT`,
    /// "command 0x%4.4x tx timeout").
    Command(Opcode),
    /// The event that ends this command (Connection Complete for Create
    /// Connection, ..).
    Event {
        /// The command.
        opcode: Opcode,
        /// The event code (`HCI_EV_*`, or the LE subevent with
        /// `HCI_EV_LE_META`).
        event: u8,
    },
    /// The transport's own operation.
    Transport,
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::CommandCredit => f.write_str("a command credit (ncmd stuck at 0)"),
            Self::Command(op) => write!(f, "the completion of command {op}"),
            Self::Event { opcode, event } => write!(f, "event {event:#04x} after command {opcode}"),
            Self::Transport => f.write_str("the transport"),
        }
    }
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A command did not encode.
    Encode(EncodeError),
    /// A caller buffer is too small.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The controller is not up (call [`init`](crate::Controller::init)
    /// first), or is already up.
    State,
    /// An inquiry longer than 60 s (`hci_inquiry`: `ir.length > 60`).
    InquiryLength(u8),
    /// No connection with this handle.
    Handle(u16),
}

/// What the controller or this driver does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The controller is unconfigured (`HCI_QUIRK_RAW_DEVICE`, an invalid
    /// address, external configuration): only the basic reads ran
    /// (`-EOPNOTSUPP` from `hci_inquiry`).
    Unconfigured,
    /// No BR/EDR (`LMP_NO_BREDR`, or BR/EDR disabled on the host).
    Bredr,
    /// No LE.
    Le,
    /// The connection table is full.
    Connections,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}

impl From<EncodeError> for Error {
    fn from(e: EncodeError) -> Self {
        Error::Invalid(Invalid::Encode(e))
    }
}

impl From<XportError> for Error {
    fn from(e: XportError) -> Self {
        match e {
            XportError::Gone => Error::ControllerGone,
            e => Error::Transport(e),
        }
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "bt-hci: waiting for {waiting_for}: {timeout}"),
            Self::ControllerGone => f.write_str("bt-hci: controller gone"),
            Self::Transport(e) => write!(f, "bt-hci: transport error {e:?}"),
            Self::Status { opcode, status } => {
                write!(
                    f,
                    "bt-hci: command {opcode} failed with status {status:#04x}"
                )
            }
            Self::HardwareError { code } => write!(f, "bt-hci: hardware error {code:#04x}"),
            Self::Malformed { opcode } => write!(f, "bt-hci: malformed reply to {opcode}"),
            Self::Invalid(i) => write!(f, "bt-hci: invalid argument {i:?}"),
            Self::Unsupported(u) => write!(f, "bt-hci: unsupported {u:?}"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's [`Error`].
pub type Result<T, E = Error> = core::result::Result<T, E>;
