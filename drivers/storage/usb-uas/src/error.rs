//! Errors the UAS transport reports: the shared [`hw::Error`] shape with
//! this crate's vocabulary.
//!
//! | Kind | Here |
//! |------|------|
//! | `Timeout { waiting_for, .. }` | a command, task management function or drain missed its [`Timeouts`](crate::Timeouts) bound, or a host operation timed out ([`Wait`] names it) |
//! | `Gone` | the device left the bus or its host controller is gone (Linux `DID_NO_CONNECT`): retrying is pointless |
//! | `Invalid(_)` | the caller passed something the transport cannot use, or called it in the wrong state ([`Invalid`]) |
//! | `Unsupported(_)` | the device or host cannot do UAS as asked ([`Unsupported`]) |
//! | `Device(_)` | a transfer failed, the USB core reported an error, or no tag is free ([`Fault`]) |

use usb::TransferError;

use crate::detect::Decline;

hw::errors! {
    /// What a wait or a failing host operation was for.
    pub enum Wait {
        /// A command's Sense or Response IU.
        Command => "command status",
        /// A task management function's Response IU.
        TaskManagement => "task management response",
        /// In-flight commands to drain (`uas_wait_for_pending_cmnds`).
        Drain => "pending commands to drain",
        /// SET_INTERFACE.
        SetInterface => "SET_INTERFACE",
        /// Stream allocation (`usb_alloc_streams`).
        AllocStreams => "stream allocation",
        /// Stream release (`usb_free_streams`).
        FreeStreams => "stream release",
        /// Cancelling transfers (`usb_kill_anchored_urbs`, `usb_unlink_urb`).
        Cancel => "transfer cancellation",
        /// CLEAR_FEATURE(ENDPOINT_HALT) after a stalled pipe.
        ClearHalt => "CLEAR_FEATURE(ENDPOINT_HALT)",
        /// The host-side endpoint reset after a transaction error or babble.
        ResetEndpoint => "the host endpoint reset",
    }
    /// Arguments the transport rejected.
    pub enum Invalid {
        /// The IU buffer is too short for the tag table.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// The IU buffer's bus address is not aligned as required.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A CDB longer than 16 bytes (additional CDB bytes are not carried).
        CdbTooLong(u8) => "CDB of {} bytes (at most 16)",
        /// [`Uas::command`](crate::Uas::command) needs the tag table to be
        /// otherwise idle (it would swallow other commands' completions).
        CommandsInFlight => "other commands in flight",
        /// A tag that is not in flight.
        Tag(u16) => "tag {} not in flight",
        /// The binding has no configured endpoints (before
        /// [`configure_endpoints`](crate::Uas::configure_endpoints), after
        /// [`disconnect`](crate::Uas::disconnect) or
        /// [`unbind`](crate::Uas::unbind)).
        NotConfigured => "endpoints not configured",
    }
    /// What the device or host cannot do.
    pub enum Unsupported {
        /// No mass-storage interface, or `uas_use_uas_driver` declined a
        /// UAS-only interface.
        Declined(Option<Decline>) => "no usable mass-storage interface ({:?})",
        /// The host refused streams on a SuperSpeed device.
        Streams => "the host cannot do bulk streams",
        /// Fewer than 3 streams (or tags) leave no usable command tag.
        QueueDepth(u16) => "queue depth {} leaves no command tag",
        /// The host controller cannot do an operation the transport needs
        /// (per-transfer cancel, for one).
        Host => "the host controller cannot do this",
    }
    /// What went wrong on the bus.
    pub enum Fault {
        /// A host operation failed (`during` says which).
        Transfer { error: TransferError, during: Wait } => "{error} during {during}",
        /// A USB core request failed (SET_INTERFACE, CLEAR_HALT).
        Usb(usb::Error) => "{}",
        /// No free tag, or the host's ring is full and nothing was queued
        /// (Linux `SCSI_MLQUEUE_DEVICE_BUSY`): retry after completions.
        Busy => "busy: retry after completions",
    }
}

/// No free tag, or nothing could be queued: `Error::Device(Fault::Busy)`.
pub const BUSY: Error = Error::Device(Fault::Busy);

/// A host transfer status during `what`, with a departed device or
/// controller as [`Error::Gone`] and a host timeout as
/// [`Error::Timeout`].
#[must_use]
pub const fn transfer(what: Wait, e: TransferError) -> Error {
    match e {
        TransferError::Disconnected | TransferError::ControllerGone => Error::Gone,
        TransferError::Timeout(t) => Error::Timeout {
            waiting_for: what,
            timeout: t,
        },
        TransferError::Unsupported => Error::Unsupported(Unsupported::Host),
        e => Error::Device(Fault::Transfer {
            error: e,
            during: what,
        }),
    }
}

/// Is the device or controller gone (retrying is pointless)?
#[inline]
#[must_use]
pub const fn is_gone(e: &Error) -> bool {
    matches!(e.kind(), hw::Kind::Gone)
}

/// A USB core error (SET_INTERFACE, CLEAR_HALT) as this crate's: a
/// departed device or controller is [`Error::Gone`], anything else
/// [`Fault::Usb`].
#[must_use]
pub const fn usb(e: usb::Error) -> Error {
    match e {
        usb::Error::Gone | usb::Error::Device(usb::Fault::Disconnected) => Error::Gone,
        e => Error::Device(Fault::Usb(e)),
    }
}
