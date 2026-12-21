//! Errors the driver reports to its caller: the shared [`hw::Error`] shape
//! with this crate's vocabulary.
//!
//! Every kind names a decision the caller may have to make: wait and retry
//! (`Invalid(RingFull)`), reset the controller (`Device(ControllerError)`),
//! give up on the device (`Device(Command(code))` with a device-side code),
//! or report a bug (`Device(Protocol)`). `Gone` is a register read of all
//! ones (Linux `xhci_handshake` returns `-ENODEV`).

use core::fmt;

use hw::RingError;

use crate::wire::CompletionCode;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// Controller Save State completion.
        Save => "USBSTS.SSS to clear",
        /// Controller Restore State completion.
        Restore => "USBSTS.RSS to clear",
        /// U3 entry.
        U3 => "port suspend",
        /// Link resume completion.
        U0 => "port resume",
        /// Port change after runtime resume.
        Wake => "port wake",
        /// USBSTS.HCH to set after clearing Run/Stop (Linux `xhci_halt`).
        Halted => "USBSTS.HCH to set (halt)",
        /// USBSTS.HCH to clear after setting Run/Stop (`xhci_start`).
        Running => "USBSTS.HCH to clear (start)",
        /// USBCMD.HCRST to self-clear (`xhci_reset`).
        Reset => "USBCMD.HCRST to clear (reset)",
        /// USBSTS.CNR to clear: ready for operational writes (`xhci_reset`,
        /// `quirk_usb_handoff_xhci`).
        ControllerReady => "USBSTS.CNR to clear",
        /// USBSTS.HSE after zeroing the 64-bit registers (`xhci_zero_64b_regs`).
        HostSystemError => "USBSTS.HSE after zeroing 64-bit registers",
        /// The BIOS to release USBLEGSUP HC BIOS Owned (`quirk_usb_handoff_xhci`).
        BiosHandoff => "the BIOS to release the legacy semaphore",
        /// A Command Completion Event for the command at the ring dequeue.
        Command => "a command completion event",
        /// CRCR.CRR to clear after Command Abort (`xhci_abort_cmd_ring`).
        CommandAbort => "CRCR.CRR to clear (command abort)",
        /// The Command Ring Stopped event after CRR cleared.
        CommandRingStopped => "the command ring stopped event",
        /// PORTSC.PRC / WRC after a port reset (USB core `hub_port_reset`).
        PortReset => "port reset to complete",
        /// A USB 3 link to leave Polling (`XHCI_PORT_POLLING_LFPS_TIME`).
        LinkTraining => "USB 3 link training",
        /// The Transfer Event of a control transfer on EP0.
        ControlTransfer => "a control transfer to complete",
        /// The ASMedia indirect-write bit in PCI configuration space to clear
        /// (`usb_asmedia_wait_write()`).
        AsmediaWrite => "the ASMedia config write bit to clear",
    }
    /// Arguments (or call orders) the driver rejected.
    pub enum Invalid {
        /// An absent or primary interrupter requested for a secondary ring.
        Interrupter(u16) => "invalid secondary interrupter {}",
        /// Unknown or stale saved register set.
        SuspendImage => "invalid xHCI suspend state",
        /// Active command ring, device resume, overcurrent or pending connect change.
        Busy => "host or port busy",
        /// Hardware LPM parameters are invalid for this port or host.
        LinkPower => "invalid link power parameters",
        /// The transfer's last byte is outside the device's DMA width.
        TransferRange { base:u64, len:u32 } => "DMA range at {base:#x} of {len} bytes exceeds address width",
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires (rings,
        /// contexts, the DCBAA and the ERST are 64-byte aligned).
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A ring buffer is not a whole number of segments, or the segment
        /// size is outside what the ring type accepts.
        RingGeometry { trbs_per_segment: u32 } => "{trbs_per_segment} TRBs per segment",
        /// A Slot ID outside `1..=MaxSlots`.
        SlotId(u8) => "no slot {}",
        /// A scratchpad entry index at or beyond the array's count.
        ScratchpadIndex(u32) => "scratchpad index {} out of range",
        /// A USB 3 operation (warm reset) on a USB 2 port.
        NotUsb3Port(u8) => "port {} is not a USB 3 port",
        /// Not enough free TRBs (or TD slots) on the ring for this request;
        /// retry after completions have been reaped.
        RingFull => "ring full",
        /// An empty or malformed isochronous transfer batch.
        Isoch => "invalid isochronous transfer",
        /// The controller must be halted (USBSTS.HCH) for this and is not
        /// (Linux `xhci_reset`: "Host controller not halted, aborting reset").
        NotHalted => "controller not halted",
        /// The controller is halted (USBSTS.HCH) and so cannot run the
        /// command ring; start it first (Linux `xhci_queue_command`:
        /// "xHCI dying or halted, can't queue_command").
        Halted => "controller halted; the command ring cannot run",
    }
    /// What the controller reported or did wrong.
    pub enum Fault {
        /// A write to a port power-management register did not latch.
        LinkPower => "link power setting did not latch",
        /// USBSTS reports HCE or HSE: the controller needs a reset and
        /// re-initialisation (spec 4.24.1).
        ControllerError => "host controller error (USBSTS.HCE/HSE)",
        /// A command completed with a non-success completion code.
        Command(CompletionCode) => "command failed: {}",
        /// A command timed out, the ring was aborted (CRCR.CA) and
        /// recovered. A lost completion can leave its effects uncertain (Linux
        /// `COMP_COMMAND_ABORTED` handling in `xhci_setup_device`).
        CommandAborted => "command timed out and was aborted",
        /// The command ring could not be stopped after an abort; Linux
        /// treats this as the host having died (`xhci_abort_cmd_ring`).
        CommandRingStuck => "command ring did not stop on abort",
        /// A Command Completion Event did not point at the command at the
        /// ring dequeue (Linux "ERROR mismatched command completion event").
        CommandMismatch => "command completion does not match dequeue",
        /// The controller violated the specification in a way the driver
        /// cannot interpret (a zero Slot ID from Enable Slot, ...).
        Protocol => "protocol violation",
        /// A Transfer Event pointed at a TRB that is not part of any TD in
        /// flight on the endpoint ring the driver was waiting on (usually
        /// an endpoint context whose TR Dequeue Pointer does not match the
        /// ring; see `InputContext::prepare_address_update`).
        UnmatchedEvent { trb_pointer: u64 } => "transfer event for TRB {trb_pointer:#x} matches no TD in flight",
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

impl fmt::Display for CompletionCode {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{self:?} ({})", self.raw())
    }
}
