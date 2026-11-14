//! Errors the driver reports to its caller.
//!
//! Every variant names a decision the caller may have to make: wait and
//! retry (`RingFull`), reset the controller (`ControllerError`), give up on
//! the device (`Command` with a device-side code), or report a bug
//! (`Protocol`).

use core::fmt;

use pure_hw::{RingError, Timeout, WaitError};

use crate::wire::CompletionCode;

/// Why an operation failed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on a register or an event elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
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
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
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

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// USBSTS.HCH to set after clearing Run/Stop (Linux `xhci_halt`).
    Halted,
    /// USBSTS.HCH to clear after setting Run/Stop (`xhci_start`).
    Running,
    /// USBCMD.HCRST to self-clear (`xhci_reset`).
    Reset,
    /// USBSTS.CNR to clear: the controller is ready for operational writes
    /// (`xhci_reset`, `quirk_usb_handoff_xhci`).
    ControllerReady,
    /// USBSTS.HSE after zeroing the 64-bit registers (`xhci_zero_64b_regs`).
    HostSystemError,
    /// The BIOS to release USBLEGSUP HC BIOS Owned (`quirk_usb_handoff_xhci`).
    BiosHandoff,
    /// A Command Completion Event for the command at the ring dequeue.
    Command,
    /// CRCR.CRR to clear after Command Abort (`xhci_abort_cmd_ring`).
    CommandAbort,
    /// The Command Ring Stopped event after CRR cleared.
    CommandRingStopped,
    /// PORTSC.PRC / WRC after a port reset (USB core `hub_port_reset`).
    PortReset,
    /// A USB 3 link to leave Polling (`XHCI_PORT_POLLING_LFPS_TIME`).
    LinkTraining,
    /// The Transfer Event of a control transfer on EP0.
    ControlTransfer,
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A buffer is too short for its purpose.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// A buffer's bus address is not aligned as the spec requires (rings,
    /// contexts, the DCBAA and the ERST are 64-byte aligned).
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A ring buffer is not a whole number of segments, or the segment size
    /// is outside what the ring type accepts.
    RingGeometry {
        /// TRBs per segment requested.
        trbs_per_segment: u32,
    },
    /// A Slot ID outside `1..=MaxSlots`.
    SlotId(u8),
    /// A scratchpad entry index at or beyond the array's count.
    ScratchpadIndex(u32),
    /// A USB 3 operation (warm reset) on a USB 2 port.
    NotUsb3Port(u8),
}

impl From<Invalid> for Error {
    #[inline]
    fn from(i: Invalid) -> Self {
        Self::Invalid(i)
    }
}

impl From<RingError> for Invalid {
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

impl Error {
    /// A [`WaitError`] from polling for `what`.
    #[must_use]
    pub fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Timeout(timeout) => Error::Timeout {
                waiting_for: what,
                timeout,
            },
            WaitError::Gone => Error::ControllerGone,
        }
    }
    /// A [`Timeout`] from waiting for `what`.
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
}

impl fmt::Display for Wait {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Halted => "USBSTS.HCH to set (halt)",
            Self::Running => "USBSTS.HCH to clear (start)",
            Self::Reset => "USBCMD.HCRST to clear (reset)",
            Self::ControllerReady => "USBSTS.CNR to clear",
            Self::HostSystemError => "USBSTS.HSE after zeroing 64-bit registers",
            Self::BiosHandoff => "BIOS to release the legacy semaphore",
            Self::Command => "a command completion event",
            Self::CommandAbort => "CRCR.CRR to clear (command abort)",
            Self::CommandRingStopped => "the command ring stopped event",
            Self::PortReset => "port reset to complete",
            Self::LinkTraining => "USB 3 link training",
            Self::ControlTransfer => "a control transfer to complete",
        })
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Self::ControllerGone => f.write_str("controller not accessible (reads all ones)"),
            Self::NotHalted => f.write_str("controller not halted"),
            Self::Halted => f.write_str("controller halted; command ring cannot run"),
            Self::ControllerError => f.write_str("host controller error (USBSTS.HCE/HSE)"),
            Self::Command(code) => write!(f, "command failed: {code:?}"),
            Self::CommandAborted => f.write_str("command timed out and was aborted"),
            Self::CommandRingStuck => f.write_str("command ring did not stop on abort"),
            Self::CommandMismatch => f.write_str("command completion does not match dequeue"),
            Self::RingFull => f.write_str("ring full"),
            Self::Invalid(i) => write!(f, "invalid argument: {i:?}"),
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
