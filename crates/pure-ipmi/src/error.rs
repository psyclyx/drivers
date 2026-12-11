//! Everything that can go wrong, as data.
//!
//! Linux hands the message layer a completion code (`IPMI_BUS_ERR` for a
//! hosed interface, `IPMI_TIMEOUT_ERR` for a BT timeout, the BMC's own code
//! otherwise). Here the same outcomes are values the caller matches on.

use core::fmt;

use pure_hw::Timeout;

use crate::regs::RegLayout;
use crate::sm::StartError;
use crate::wire::CompletionCode;
use crate::wire::msg::EncodeError;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The status register reads all ones: nothing is at these registers
    /// (`kcs_detect`/`bt_detect` "bogus address").
    ControllerGone,
    /// The interface violated the protocol beyond the state machine's
    /// retries (`SI_SM_HOSED`; Linux returns `IPMI_BUS_ERR` to the message
    /// layer and tries again a second later). The state machine has reset
    /// itself.
    Hosed,
    /// The state machine refused to start the transaction.
    Refused(StartError),
    /// The BMC answered with a non-zero completion code.
    Completion {
        /// The command.
        cmd: u8,
        /// The code.
        code: CompletionCode,
    },
    /// The response names another netfn or command than the request
    /// (`ipmi_demangle_device_id`: "Strange, didn't get the response we
    /// expected").
    UnexpectedResponse {
        /// Response netfn.
        netfn: u8,
        /// Response command.
        cmd: u8,
    },
    /// A response was too short to decode.
    Malformed {
        /// Bytes received.
        len: usize,
    },
    /// The state machine went idle in the middle of a transaction.
    UnexpectedIdle,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device or request is outside what this driver implements.
    Unsupported(Unsupported),
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A whole transaction, beyond what the state machine's own countdowns
    /// (and their retries and resets) add up to.
    Transaction,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// `regsize` not 1, 2 or 4, `regshift` outside the access, or
    /// `regspacing` smaller than `regsize`.
    RegLayout(RegLayout),
    /// A buffer is too short for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The request would not encode.
    Request(EncodeError),
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// Whatever answers at the registers does not run the IPMI state
    /// machine: the very first transaction left it hosed
    /// (`wait_for_msg_done`: "whatever's at the port is probably not an
    /// IPMI SMI interface", `-ENODEV`).
    NotIpmi,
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

impl From<StartError> for Error {
    fn from(e: StartError) -> Self {
        Error::Refused(e)
    }
}

impl From<EncodeError> for Error {
    fn from(e: EncodeError) -> Self {
        Error::Invalid(Invalid::Request(e))
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("interface not responding (status register reads all ones)")
            }
            Error::Hosed => f.write_str("interface hosed (protocol violated beyond retries)"),
            Error::Refused(e) => write!(f, "transaction refused: {e:?} ({})", e.completion_code()),
            Error::Completion { cmd, code } => {
                write!(f, "command {cmd:#04x} completed with {code}")
            }
            Error::UnexpectedResponse { netfn, cmd } => {
                write!(f, "unexpected response netfn {netfn:#04x} cmd {cmd:#04x}")
            }
            Error::Malformed { len } => write!(f, "response too short ({len} bytes)"),
            Error::UnexpectedIdle => f.write_str("state machine idle mid-transaction"),
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Wait::Transaction => f.write_str("the transaction to complete"),
        }
    }
}

impl fmt::Display for Unsupported {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Unsupported::NotIpmi => f.write_str("no IPMI state machine answers at these registers"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
