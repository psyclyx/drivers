//! Errors the driver reports to its caller.
//!
//! Every variant names a decision the caller may have to make: wait and
//! retry (`RingFull`), reset the controller (`ControllerError`), give up on
//! the device (`Command` with a device-side code), or report a bug
//! (`Protocol`).

use core::fmt;

use pure_hw::Timeout;

use crate::wire::CompletionCode;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on a register or an event elapsed.
    Timeout(Timeout),
    /// Every register reads as all ones: the controller has been removed
    /// from the bus (Linux `xhci_handshake` returns `-ENODEV`).
    ControllerGone,
    /// The controller must be halted (USBSTS.HCH) for this operation and is
    /// not (Linux `xhci_reset`: "Host controller not halted, aborting reset").
    NotHalted,
    /// The controller is halted (USBSTS.HCH) and so cannot run the command
    /// ring; start it first (Linux `xhci_queue_command`: "xHCI dying or
    /// halted, can't queue_command").
    Halted,
    /// USBSTS reports HCE (Host Controller Error) or HSE (Host System Error);
    /// the controller needs a reset and re-initialisation (spec 4.24.1).
    ControllerError,
    /// A command completed with a non-success completion code.
    Command(CompletionCode),
    /// A command timed out, the ring was aborted (CRCR.CA) and recovered.
    /// The command did not execute (Linux `COMP_COMMAND_ABORTED` /
    /// `COMP_COMMAND_RING_STOPPED` handling in `xhci_setup_device`).
    CommandAborted,
    /// The command ring could not be stopped after an abort; Linux treats
    /// this as the host having died (`xhci_abort_cmd_ring`).
    CommandRingStuck,
    /// A Command Completion Event did not point at the command we expected
    /// at the ring dequeue (Linux "ERROR mismatched command completion event").
    CommandMismatch,
    /// Not enough free TRBs on the ring for this transfer; retry after
    /// completions have been reaped.
    RingFull,
    /// A transfer or TRB argument is out of the range the hardware encodes
    /// (length above 2^17 - 1 per TRB, slot or endpoint ID out of range,
    /// buffer crossing a 64 KiB boundary where not allowed).
    InvalidArgument,
    /// The controller or the event stream violated the specification in a
    /// way the driver cannot interpret (unknown TRB type, a zero Slot ID
    /// from Enable Slot, ...).
    Protocol,
    /// A Transfer Event pointed at a TRB that is not part of any TD in
    /// flight on the endpoint ring the driver was waiting on. The usual
    /// cause is an endpoint context whose TR Dequeue Pointer does not match
    /// the ring (for example an Address Device that reused an input context
    /// written before transfers moved the EP0 ring; see
    /// `InputContext::prepare_address_update`).
    UnmatchedEvent {
        /// The TRB Pointer the event carried.
        trb_pointer: u64,
    },
    /// A feature this crate does not implement (streams, isochronous
    /// transfers, secondary interrupters) was requested.
    Unsupported,
}

impl From<Timeout> for Error {
    #[inline]
    fn from(t: Timeout) -> Self {
        Self::Timeout(t)
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout(t) => write!(f, "{t}"),
            Self::ControllerGone => f.write_str("controller not accessible (reads all ones)"),
            Self::NotHalted => f.write_str("controller not halted"),
            Self::Halted => f.write_str("controller halted; command ring cannot run"),
            Self::ControllerError => f.write_str("host controller error (USBSTS.HCE/HSE)"),
            Self::Command(code) => write!(f, "command failed: {code:?}"),
            Self::CommandAborted => f.write_str("command timed out and was aborted"),
            Self::CommandRingStuck => f.write_str("command ring did not stop on abort"),
            Self::CommandMismatch => f.write_str("command completion does not match dequeue"),
            Self::RingFull => f.write_str("ring full"),
            Self::InvalidArgument => f.write_str("invalid argument"),
            Self::Protocol => f.write_str("protocol violation"),
            Self::UnmatchedEvent { trb_pointer } => {
                write!(
                    f,
                    "transfer event for TRB {trb_pointer:#x} matches no TD in flight"
                )
            }
            Self::Unsupported => f.write_str("unsupported feature"),
        }
    }
}

impl core::error::Error for Error {}

/// `Result` with this crate's [`Error`].
pub type Result<T> = core::result::Result<T, Error>;
