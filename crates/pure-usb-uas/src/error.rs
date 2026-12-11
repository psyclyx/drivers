//! Errors the UAS transport reports.

use core::fmt;

use pure_hw::Timeout;
use pure_usb::TransferError;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What was being waited for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// The host controller is gone.
    ControllerGone,
    /// The device left the bus (Linux `DID_NO_CONNECT`).
    Disconnected,
    /// A host operation failed (`during` says which).
    Transfer {
        /// The failure.
        error: TransferError,
        /// What the transport was doing.
        during: Wait,
    },
    /// A USB core request failed (SET_INTERFACE, CLEAR_HALT).
    Usb(pure_usb::Error),
    /// No free tag, or the host's ring is full and nothing was queued
    /// (Linux `SCSI_MLQUEUE_DEVICE_BUSY`): retry after completions.
    Busy,
    /// The binding is being reset or torn down (`devinfo->resetting`).
    Resetting,
    /// The caller passed something the transport cannot use.
    Invalid(Invalid),
    /// The device or host cannot do what was asked (no UAS altsetting,
    /// streams refused on a SuperSpeed device, a quirk forbids UAS).
    Unsupported,
}

/// What a wait or a failing host operation was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A command's Sense or Response IU.
    Command,
    /// A task management function's Response IU.
    TaskManagement,
    /// In-flight commands to drain (`uas_wait_for_pending_cmnds`).
    Drain,
    /// SET_INTERFACE.
    SetInterface,
    /// Stream allocation (`usb_alloc_streams`).
    AllocStreams,
    /// Stream release (`usb_free_streams`).
    FreeStreams,
    /// Cancelling transfers on a pipe (`usb_kill_anchored_urbs`).
    Cancel,
    /// CLEAR_FEATURE(ENDPOINT_HALT) after a stalled pipe.
    ClearHalt,
}

/// Arguments the transport rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// The IU buffer is too short for the tag table.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// The IU buffer's bus address is not aligned as required.
    BufferMisaligned {
        /// Required alignment.
        align: u64,
    },
    /// A CDB longer than 16 bytes (additional CDB bytes are not carried).
    CdbTooLong(u8),
    /// [`Uas::command`](crate::Uas::command) needs the tag table to be
    /// otherwise idle (it would swallow other commands' completions).
    CommandsInFlight,
    /// A tag that is not in flight.
    Tag(u16),
}

/// A `Result` with this crate's [`Error`].
pub type Result<T> = core::result::Result<T, Error>;

impl Error {
    /// A host transfer error during `what`, with disconnects and
    /// controller loss mapped to their own variants.
    #[must_use]
    pub const fn transfer(what: Wait, e: TransferError) -> Self {
        match e {
            TransferError::Disconnected => Self::Disconnected,
            TransferError::ControllerGone => Self::ControllerGone,
            TransferError::Timeout(t) => Self::Timeout {
                waiting_for: what,
                timeout: t,
            },
            TransferError::Unsupported => Self::Unsupported,
            e => Self::Transfer {
                error: e,
                during: what,
            },
        }
    }
    /// Is the device or controller gone (retrying is pointless)?
    #[must_use]
    pub const fn is_gone(&self) -> bool {
        match self {
            Self::Disconnected | Self::ControllerGone => true,
            Self::Usb(e) => e.is_gone(),
            _ => false,
        }
    }
}

impl From<Invalid> for Error {
    fn from(i: Invalid) -> Self {
        Self::Invalid(i)
    }
}

impl From<pure_usb::Error> for Error {
    fn from(e: pure_usb::Error) -> Self {
        match e {
            pure_usb::Error::Disconnected => Self::Disconnected,
            pure_usb::Error::ControllerGone => Self::ControllerGone,
            e => Self::Usb(e),
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Command => "command status",
            Self::TaskManagement => "task management response",
            Self::Drain => "pending commands to drain",
            Self::SetInterface => "SET_INTERFACE",
            Self::AllocStreams => "stream allocation",
            Self::FreeStreams => "stream release",
            Self::Cancel => "transfer cancellation",
            Self::ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
        })
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "uas: timed out waiting for {waiting_for} ({timeout})"),
            Self::ControllerGone => f.write_str("uas: host controller gone"),
            Self::Disconnected => f.write_str("uas: device disconnected"),
            Self::Transfer { error, during } => write!(f, "uas: {error:?} during {during}"),
            Self::Usb(e) => write!(f, "uas: {e:?}"),
            Self::Busy => f.write_str("uas: busy"),
            Self::Resetting => f.write_str("uas: resetting"),
            Self::Invalid(i) => write!(f, "uas: invalid argument: {i:?}"),
            Self::Unsupported => f.write_str("uas: unsupported"),
        }
    }
}

impl core::error::Error for Error {}
