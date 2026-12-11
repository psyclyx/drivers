//! Errors the driver reports: the shared [`hw::Error`] shape with this
//! crate's vocabulary.
//!
//! | Kind | Here |
//! |------|------|
//! | `Timeout { waiting_for, .. }` | a class request or SET_INTERFACE the host gave up on ([`Wait`] names it) |
//! | `Gone` | the host controller is gone |
//! | `Invalid(_)` | the caller passed something the driver cannot use ([`Invalid`]) |
//! | `Unsupported(_)` | not implemented here or not offered by the device ([`Unsupported`]) |
//! | `Device(_)` | the device left, a request failed, or its descriptors or answers are unusable ([`Fault`]) |
//!
//! [`ErrorExt`] asks the questions Linux asks of an errno (`-ENODEV`,
//! `-EPIPE`), and [`transfer`] turns a host's transfer status into an
//! [`Error`] naming the request.

use core::fmt;

use usb::host::TransferError;

use crate::clock::ClockError;
use crate::format::Request;
use crate::packet::SizeError;
use crate::quirks::AudioQuirks;

hw::errors! {
    /// What a wait or a failing request was for.
    pub enum Wait {
        /// UAC1 SET_CUR / GET_CUR of an endpoint's sampling frequency.
        EndpointRate => "endpoint sampling frequency",
        /// SET_CUR of the pitch control.
        Pitch => "pitch control",
        /// UAC2 GET_CUR / SET_CUR of a clock source's SAM_FREQ.
        ClockRate => "clock sampling frequency",
        /// UAC2 GET_RANGE of a clock source's SAM_FREQ.
        ClockRange => "clock frequency range",
        /// UAC2 GET_CUR of a clock source's CLOCK_VALID.
        ClockValid => "clock validity",
        /// UAC2 GET_CUR / SET_CUR of a clock selector.
        ClockSelector => "clock selector",
        /// SET_INTERFACE (with the host's endpoint reconfiguration).
        SetInterface => "SET_INTERFACE",
        /// Cancelling the isochronous packets of an endpoint.
        Cancel => "isochronous cancel",
        /// The probe-time setup of one format (`__snd_usb_parse_audio_interface`
        /// ignores its failures).
        FormatSetup => "format setup at bind",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too small for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as required.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// Packet sizing parameters were refused.
        Sizing(SizeError) => "packet sizing: {}",
        /// A stream built for the other direction.
        Direction => "opened format has the other direction",
        /// The configuration's raw bytes were cut short
        /// ([`Configuration::raw_complete`](usb::config::Configuration::raw_complete)
        /// is false): parse it with a larger `R`.
        RawIncomplete => "configuration longer than its kept raw bytes",
    }
    /// What is not implemented or not offered.
    pub enum Unsupported {
        /// USB Audio Class 3.0.
        Uac3 => "USB Audio Class 3.0",
        /// Low-speed audio ("low speed audio streaming not supported").
        LowSpeed => "low-speed audio streaming",
        /// No format of the function matches the request.
        Format(Request) => "no format for {:?}",
        /// The host has no isochronous support.
        Isochronous => "isochronous transfers on this host",
        /// A device quirk this driver does not implement (`TX_LENGTH`).
        Quirk(AudioQuirks) => "device quirk {:?}",
    }
    /// What the device did wrong.
    pub enum Fault {
        /// The device left the bus.
        Disconnected => "device disconnected",
        /// A control request failed (stall, babble, transaction error).
        Transfer { error: TransferError, during: Wait } => "{error} during {during}",
        /// The USB core failed underneath (SET_INTERFACE and its host-side
        /// endpoint reconfiguration) in a way not mapped above.
        Usb(usb::Error) => "usb: {}",
        /// The device's descriptors or answers cannot be used.
        Protocol(Protocol) => "{}",
    }
}

/// The device left the bus: `Error::Device(Fault::Disconnected)`.
pub const DISCONNECTED: Error = Error::Device(Fault::Disconnected);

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
}

impl fmt::Display for Protocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoHeader => f.write_str("no AudioControl header"),
            Self::EmptyFunction => f.write_str("audio function lists no streaming interface"),
            Self::NoAssociation => f.write_str("UAC2 function without an interface association"),
            Self::NoFormats => f.write_str("no usable streaming format"),
            Self::Clock(c) => write!(f, "clock: {c}"),
        }
    }
}

impl From<Protocol> for Error {
    #[inline]
    fn from(p: Protocol) -> Self {
        Self::Device(Fault::Protocol(p))
    }
}

impl From<ClockError> for Error {
    #[inline]
    fn from(c: ClockError) -> Self {
        Protocol::Clock(c).into()
    }
}

/// A host transfer status during `what` as an [`Error`]: a disconnect is
/// [`DISCONNECTED`], controller loss is `Gone`, a timeout is
/// `Timeout { waiting_for: what }`.
#[must_use]
pub const fn transfer(what: Wait, e: TransferError) -> Error {
    match e {
        TransferError::Disconnected => DISCONNECTED,
        TransferError::ControllerGone => Error::Gone,
        TransferError::Timeout(timeout) => Error::Timeout {
            waiting_for: what,
            timeout,
        },
        TransferError::Unsupported => Error::Unsupported(Unsupported::Isochronous),
        error => Error::Device(Fault::Transfer {
            error,
            during: what,
        }),
    }
}

/// A USB core error during `what` in this crate's terms (the core's
/// transfer failures and timeouts are renamed to `what`).
#[must_use]
pub const fn usb(what: Wait, e: usb::Error) -> Error {
    match e {
        usb::Error::Gone => Error::Gone,
        usb::Error::Device(usb::Fault::Disconnected) => DISCONNECTED,
        usb::Error::Device(usb::Fault::Transfer { error, .. }) => transfer(what, error),
        usb::Error::Timeout { timeout, .. } => Error::Timeout {
            waiting_for: what,
            timeout,
        },
        other => Error::Device(Fault::Usb(other)),
    }
}

/// The questions Linux asks of an errno, on [`Error`].
pub trait ErrorExt {
    /// The device or host is gone (stop everything; Linux `-ENODEV`).
    fn is_gone(&self) -> bool;
    /// A request stalled (`-EPIPE`).
    fn is_stall(&self) -> bool;
}

impl ErrorExt for Error {
    #[inline]
    fn is_gone(&self) -> bool {
        matches!(self, Self::Gone | Self::Device(Fault::Disconnected))
    }
    #[inline]
    fn is_stall(&self) -> bool {
        matches!(
            self,
            Self::Device(Fault::Transfer {
                error: TransferError::Stall,
                ..
            })
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::Timeout;
    use std::string::ToString;

    #[test]
    fn mappings() {
        assert_eq!(
            transfer(Wait::Pitch, TransferError::Disconnected),
            DISCONNECTED
        );
        assert!(transfer(Wait::Pitch, TransferError::ControllerGone).is_gone());
        assert!(transfer(Wait::Pitch, TransferError::Stall).is_stall());
        let t = Timeout::new(core::time::Duration::from_secs(5));
        assert_eq!(
            usb(
                Wait::SetInterface,
                usb::Error::Timeout {
                    waiting_for: usb::Wait::SetInterface,
                    timeout: t
                }
            ),
            Error::Timeout {
                waiting_for: Wait::SetInterface,
                timeout: t
            }
        );
        assert_eq!(
            Error::from(Protocol::NoFormats).to_string(),
            "no usable streaming format"
        );
    }
}
