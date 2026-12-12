//! Errors the driver reports: the shared [`hw::Error`] shape with this
//! crate's vocabulary.
//!
//! | Kind | Here |
//! |------|------|
//! | `Timeout { waiting_for, .. }` | a class request, SET_INTERFACE, a cancel or a halt clear the host gave up on ([`Wait`] names it) |
//! | `Gone` | the host controller is gone |
//! | `Invalid(_)` | the caller passed something the driver cannot use ([`Invalid`]) |
//! | `Unsupported(_)` | not implemented here or not offered by the device ([`Unsupported`]) |
//! | `Device(_)` | the device left, a request failed or was refused with an error code, or its descriptors or answers are unusable ([`Fault`]) |

use core::fmt;

use usb::host::TransferError;

use crate::streaming::State;
use crate::wire::request::{Query, RequestError};

hw::errors! {
    /// What a wait or a failing request was for.
    pub enum Wait {
        /// A request on `VS_PROBE_CONTROL`.
        Probe => "VS_PROBE_CONTROL",
        /// A request on `VS_COMMIT_CONTROL`.
        Commit => "VS_COMMIT_CONTROL",
        /// A request on a unit or terminal control.
        Control { unit: u8, selector: u8 } => "control {selector} of entity {unit}",
        /// `GET_CUR(VC_REQUEST_ERROR_CODE_CONTROL)` after a stall.
        ErrorCode => "VC_REQUEST_ERROR_CODE_CONTROL",
        /// SET_INTERFACE (with the host's endpoint reconfiguration).
        SetInterface => "SET_INTERFACE",
        /// Cancelling the stream's or the status endpoint's transfers.
        Cancel => "cancelling transfers",
        /// CLEAR_FEATURE(ENDPOINT_HALT) on the bulk streaming endpoint.
        ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
        /// Submitting a transfer.
        Submit => "submitting a transfer",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too small for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// The configuration's raw bytes were cut short: parse it with a
        /// larger `R`.
        RawIncomplete => "configuration longer than its kept raw bytes",
        /// No control with this entity and selector in the chain.
        NoControl { unit: u8, selector: u8 } => "no control {selector} on entity {unit}",
        /// The control does not support the request (Linux `-EACCES`/`-EINVAL`).
        Request { query: Query, selector: u8 } => "control {selector} does not support {query:?}",
        /// A value of the wrong size for the control.
        ValueSize { need: u16, have: usize } => "control value needs {need} bytes, got {have}",
        /// The stream is not in a state that allows this.
        State(State) => "stream is {:?}",
        /// The stream has no such format or frame.
        NoFrame => "no frame for the requested format",
    }
    /// What is not implemented or not offered.
    pub enum Unsupported {
        /// A video output (host to device) stream.
        Output => "video output streams",
        /// The Apple built-in iSight's proprietary payload format.
        Isight => "built-in iSight payloads",
        /// The host has no isochronous support.
        Isochronous => "isochronous transfers on this host",
        /// An extension unit control larger than a [`crate::ControlValue`].
        LargeControl(u16) => "control of {} bytes",
    }
    /// What the device did wrong.
    pub enum Fault {
        /// The device left the bus.
        Disconnected => "device disconnected",
        /// A request failed (stall, babble, transaction error).
        Transfer { error: TransferError, during: Wait } => "{error} during {during}",
        /// A request stalled and `VC_REQUEST_ERROR_CODE_CONTROL` said why.
        Request { error: RequestError, during: Wait } => "{during}: {error}",
        /// A reply shorter than the request (Linux `-EIO`).
        Short { got: u32, want: u16, during: Wait } => "{during}: {got} of {want} bytes",
        /// The USB core failed underneath in a way not mapped above.
        Usb(usb::Error) => "usb: {}",
        /// The descriptors or answers cannot be used.
        Protocol(Protocol) => "{}",
        /// No altsetting carries the negotiated bandwidth (Linux `-EIO`
        /// "No fast enough alt setting", or `-ENOSPC` from the probe).
        Bandwidth(u32) => "no altsetting carries {} bytes per interval",
    }
}

/// The device left the bus: `Error::Device(Fault::Disconnected)`.
pub const DISCONNECTED: Error = Error::Device(Fault::Disconnected);

/// What the device described or answered that cannot be used.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Protocol {
    /// No VideoControl interface.
    NoVideoControl,
    /// A VideoControl class descriptor Linux refuses (by subtype).
    BadControlDescriptor(u8),
    /// No valid video chain ("No valid video chain found").
    NoChain,
    /// Interface `.0` is not a streaming interface.
    NoStreaming(u8),
    /// Interface `.0` has no class-specific streaming descriptors.
    NoStreamingDescriptors(u8),
    /// A VideoStreaming descriptor Linux refuses (by subtype).
    BadStreamingDescriptor(u8),
    /// Interface `.0` defines no supported format.
    NoFormats(u8),
    /// The default format has no frame ("No frame descriptor found for
    /// the default format").
    NoFrames,
    /// The transfer size negotiated is zero (Linux fails the URB
    /// allocation, `-ENOMEM`).
    NoPayload,
}

impl fmt::Display for Protocol {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NoVideoControl => f.write_str("no VideoControl interface"),
            Self::BadControlDescriptor(s) => write!(f, "VideoControl descriptor {s} invalid"),
            Self::NoChain => f.write_str("no valid video chain"),
            Self::NoStreaming(i) => write!(f, "interface {i} is not a video streaming interface"),
            Self::NoStreamingDescriptors(i) => {
                write!(
                    f,
                    "interface {i} has no class-specific streaming descriptors"
                )
            }
            Self::BadStreamingDescriptor(s) => write!(f, "VideoStreaming descriptor {s} invalid"),
            Self::NoFormats(i) => write!(f, "interface {i} has no supported formats"),
            Self::NoFrames => f.write_str("no frame descriptor for the default format"),
            Self::NoPayload => f.write_str("zero transfer size negotiated"),
        }
    }
}

impl From<Protocol> for Error {
    #[inline]
    fn from(p: Protocol) -> Self {
        Self::Device(Fault::Protocol(p))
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

/// A USB core error during `what` in this crate's terms.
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
    /// A request stalled without an error code to say why (`-EPIPE`).
    fn is_stall(&self) -> bool;
    /// A transaction error (`-EPROTO`).
    fn is_proto(&self) -> bool;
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
    #[inline]
    fn is_proto(&self) -> bool {
        matches!(
            self,
            Self::Device(Fault::Transfer {
                error: TransferError::TransactionError,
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
            transfer(Wait::Probe, TransferError::Disconnected),
            DISCONNECTED
        );
        assert!(transfer(Wait::Probe, TransferError::ControllerGone).is_gone());
        assert!(transfer(Wait::Commit, TransferError::Stall).is_stall());
        assert!(transfer(Wait::Commit, TransferError::TransactionError).is_proto());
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
            Error::Device(Fault::Request {
                error: RequestError::OutOfRange,
                during: Wait::Control {
                    unit: 2,
                    selector: 2
                }
            })
            .to_string(),
            "control 2 of entity 2: out of range"
        );
        assert_eq!(
            Error::from(Protocol::NoChain).to_string(),
            "no valid video chain"
        );
    }
}
