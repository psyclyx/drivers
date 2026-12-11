//! Errors the driver reports.

use core::fmt;

use pure_hw::Timeout;
use pure_usb::host::TransferError;

use crate::clock::ClockError;
use crate::format::SyncError;
use crate::packet::SizeError;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The host controller is gone.
    ControllerGone,
    /// The device left the bus.
    Disconnected,
    /// A control transfer failed (stall, babble, transaction error); the
    /// request is in `during`.
    Transfer {
        /// The failure.
        error: TransferError,
        /// What the driver was doing.
        during: Wait,
    },
    /// The USB core failed underneath (SET_INTERFACE and its host-side
    /// endpoint reconfiguration).
    Usb(pure_usb::Error),
    /// The device's descriptors or answers cannot be used.
    Protocol(Protocol),
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// Something this driver does not implement or the device does not
    /// offer.
    Unsupported(Unsupported),
}

/// Result with [`Error`].
pub type Result<T> = core::result::Result<T, Error>;

/// What a wait or a failing request was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Wait {
    /// UAC1 SET_CUR / GET_CUR of an endpoint's sampling frequency.
    EndpointRate,
    /// SET_CUR of the pitch control.
    Pitch,
    /// UAC2 GET_CUR / SET_CUR of a clock source's SAM_FREQ.
    ClockRate,
    /// UAC2 GET_RANGE of a clock source's SAM_FREQ.
    ClockRange,
    /// UAC2 GET_CUR of a clock source's CLOCK_VALID.
    ClockValid,
    /// UAC2 GET_CUR / SET_CUR of a clock selector.
    ClockSelector,
    /// SET_INTERFACE (with the host's endpoint reconfiguration).
    SetInterface,
    /// Cancelling the isochronous packets of an endpoint.
    Cancel,
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::EndpointRate => "endpoint sampling frequency",
            Self::Pitch => "pitch control",
            Self::ClockRate => "clock sampling frequency",
            Self::ClockRange => "clock frequency range",
            Self::ClockValid => "clock validity",
            Self::ClockSelector => "clock selector",
            Self::SetInterface => "SET_INTERFACE",
            Self::Cancel => "isochronous cancel",
        })
    }
}

/// What the device described or answered that cannot be used.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Protocol {
    /// No class-specific AC header ("cannot find UAC_HEADER").
    NoHeader,
    /// The UAC1 header lists no streaming interface ("skipping empty
    /// audio interface").
    EmptyFunction,
    /// A UAC2 function without an interface association.
    NoAssociation,
    /// No streaming altsetting yielded a usable format.
    NoFormats,
    /// The clock walk failed.
    Clock(ClockError),
    /// The UAC2 range request returned nothing usable.
    NoRates,
    /// A sync endpoint descriptor is inconsistent ("invalid sync pipe").
    SyncEndpoint(SyncError),
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too small for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as required.
    BufferMisaligned {
        /// Required alignment.
        align: u64,
    },
    /// Packet sizing parameters were refused.
    Sizing(SizeError),
    /// A completion for an endpoint or token this stream does not own.
    Completion,
}

/// What is not implemented or not offered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// USB Audio Class 3.0.
    Uac3,
    /// Low-speed audio ("low speed audio streaming not supported").
    LowSpeed,
    /// No format of the function matches the request.
    Format,
    /// The host has no isochronous support.
    Isochronous,
    /// A device quirk this driver does not implement (`TX_LENGTH`).
    Quirk,
}

impl From<Invalid> for Error {
    fn from(i: Invalid) -> Self {
        Self::Invalid(i)
    }
}
impl From<Protocol> for Error {
    fn from(p: Protocol) -> Self {
        Self::Protocol(p)
    }
}
impl From<Unsupported> for Error {
    fn from(u: Unsupported) -> Self {
        Self::Unsupported(u)
    }
}
impl From<ClockError> for Error {
    fn from(c: ClockError) -> Self {
        Self::Protocol(Protocol::Clock(c))
    }
}
impl From<pure_usb::Error> for Error {
    fn from(e: pure_usb::Error) -> Self {
        match e {
            pure_usb::Error::ControllerGone => Self::ControllerGone,
            pure_usb::Error::Disconnected => Self::Disconnected,
            pure_usb::Error::Transfer {
                error: TransferError::Timeout(t),
                ..
            }
            | pure_usb::Error::Timeout { timeout: t, .. } => Self::Timeout {
                waiting_for: Wait::SetInterface,
                timeout: t,
            },
            other => Self::Usb(other),
        }
    }
}

impl Error {
    /// A transfer error during `what`, mapped as the USB core does: a
    /// disconnect or controller loss is the top-level variant, a timeout
    /// is [`Error::Timeout`].
    #[must_use]
    pub const fn transfer(what: Wait, e: TransferError) -> Self {
        match e {
            TransferError::Disconnected => Self::Disconnected,
            TransferError::ControllerGone => Self::ControllerGone,
            TransferError::Timeout(t) => Self::Timeout {
                waiting_for: what,
                timeout: t,
            },
            TransferError::Unsupported => Self::Unsupported(Unsupported::Isochronous),
            error => Self::Transfer {
                error,
                during: what,
            },
        }
    }

    /// Is the device or host gone (stop everything)?
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        matches!(self, Self::Disconnected | Self::ControllerGone)
    }

    /// Was it a STALL?
    #[must_use]
    pub const fn is_stall(&self) -> bool {
        matches!(
            self,
            Self::Transfer {
                error: TransferError::Stall,
                ..
            }
        )
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{waiting_for}: {timeout}"),
            Self::ControllerGone => f.write_str("host controller gone"),
            Self::Disconnected => f.write_str("device disconnected"),
            Self::Transfer { error, during } => write!(f, "{during}: {error:?}"),
            Self::Usb(e) => write!(f, "usb: {e}"),
            Self::Protocol(p) => write!(f, "protocol: {p:?}"),
            Self::Invalid(i) => write!(f, "invalid: {i:?}"),
            Self::Unsupported(u) => write!(f, "unsupported: {u:?}"),
        }
    }
}
