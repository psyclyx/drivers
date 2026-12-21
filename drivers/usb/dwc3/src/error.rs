//! Errors the driver reports to its caller: the shared [`hw::Error`] shape
//! with this crate's vocabulary. A register read of all ones is
//! [`Error::Gone`].

use crate::wire::cmd::CmdStatus;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `DCTL.CSFTRST` to self-clear (`dwc3_core_soft_reset()`).
        CoreSoftReset => "DCTL.CSFTRST to clear (core soft reset)",
        /// `DSTS.DEVCTRLHLT` to follow `DCTL.RUN_STOP`
        /// (`dwc3_gadget_run_stop()`).
        RunStop => "DSTS.DEVCTRLHLT to follow DCTL.RUN_STOP",
        /// An endpoint command's `DEPCMD.CMDACT` to clear
        /// (`dwc3_send_gadget_ep_cmd()`), on this physical endpoint.
        EpCommand(u8) => "DEPCMD.CMDACT to clear on physical endpoint {}",
        /// `DGCMD.CMDACT` to clear (`dwc3_send_gadget_generic_command()`).
        GenericCommand => "DGCMD.CMDACT to clear",
        /// The End Transfer Command Complete event on this physical
        /// endpoint (`DWC3_EP_END_TRANSFER_PENDING`).
        EndTransfer(u8) => "the End Transfer completion on physical endpoint {}",
        /// Control endpoint back in its SETUP phase before a
        /// device-initiated disconnect (`DWC3_PULL_UP_TIMEOUT`).
        SetupPhase => "ep0 to return to the SETUP phase",
        /// `DSTS.DCNRD` to clear, or the link to reach a requested state
        /// (`dwc3_gadget_set_link_state()`: 10000 × 5 µs).
        LinkState => "the link state change to be accepted",
        /// Mode-switch synchronisation after `GCTL.CORESOFTRESET`
        /// (`__dwc3_set_mode()`: a fixed 100 ms).
        ModeSwitch => "clock synchronisation after GCTL.CORESOFTRESET",
    }
    /// Arguments or call orders the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the controller needs.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// Not enough free TRBs (or request slots) on the endpoint's ring;
        /// retry after completions are reaped (Linux leaves the request
        /// pending).
        RingFull => "endpoint ring full",
        /// A TRB exceeds its 24-bit length field or a bus address exceeds AWIDTH.
        DmaRange => "DWC3 DMA range out of bounds",
        /// A physical endpoint number the controller does not have.
        Endpoint(u8) => "no physical endpoint {}",
        /// The endpoint is not enabled.
        NotEnabled => "endpoint not enabled",
        /// The endpoint's transfer is not started (Start Transfer first).
        NotStarted => "endpoint transfer not started",
        /// A command is already active on this physical endpoint
        /// (`DEPCMD.CMDACT` still set).
        CommandBusy(u8) => "a command is still active on physical endpoint {}",
        /// The controller is not in the role this needs.
        WrongRole => "controller not in the role this needs",
        /// The control endpoint is not in a phase that accepts this.
        Ep0Phase => "ep0 not in a phase that accepts this",
        /// The request is empty or has more segments than the ring holds.
        Request => "request has no segments or too many",
        /// No such request (a stale cookie).
        NoSuchRequest => "no such request on the endpoint",
        /// A halt on an endpoint with a transfer in flight (`-EAGAIN`).
        TransferInFlight => "transfer in flight; halt refused",
        /// The endpoint type cannot do this (halt on isochronous).
        EndpointType => "endpoint type does not allow this",
        /// A stream endpoint holds a request marked `is_last`: nothing more
        /// is put on the ring until its transfer completes
        /// (`DWC3_EP_WAIT_TRANSFER_COMPLETE`; Linux leaves the request
        /// pending).
        StreamTransfer => "stream transfer still active; queue after it completes",
        /// Remote wake is disabled, not armed or invalid in this link state.
        Wakeup => "remote wakeup is unavailable",
        /// Invalid external DMA endpoint, event number or transfer address.
        Offload => "invalid offload configuration",
        /// The IN endpoints of a configuration do not each fit a packet's TX
        /// FIFO, or an endpoint's FIFO does not fit what is left
        /// (`dwc3_gadget_check_config()`, `dwc3_gadget_resize_tx_fifos()`:
        /// `-ENOMEM`).
        TxFifo { need: u32, have: u32 } => "TX FIFOs need {need} words, the RAM has {have}",
    }
    /// What the controller or this driver does not offer.
    pub enum Unsupported {
        /// GSNPSID is not a DWC_usb3/31/32 ("this is not a DesignWare USB3
        /// DRD Core").
        NotDwc3 { snpsid: u32 } => "GSNPSID {snpsid:#010x} is not a DesignWare USB3 core",
        /// The controller was synthesised without this role
        /// (`GHWPARAMS0.MODE`).
        Role => "role not synthesised in this controller",
        /// The OTG block's ID-pin state machine (not implemented).
        OtgBlock => "the OTG block state machine",
    }
    /// What the controller reported or did wrong.
    pub enum Fault {
        /// An endpoint command completed with a non-zero status (`No
        /// Resource`, `Bus Expiry`).
        Command { ep: u8, status: CmdStatus } => "endpoint command on physical endpoint {ep} failed: {status:?}",
        /// A generic command completed with a non-zero status.
        GenericCommand(u8) => "generic command failed with status {}",
        /// GEVNTCOUNT exceeds the event buffer: the driver and the
        /// controller disagree on what was consumed; reinitialise the core
        /// (`dwc3_check_event_buf()`).
        EventCount { count: u32, len: u32 } => "event count {count} exceeds the {len}-byte buffer",
        /// The controller returned a TRB or event the driver cannot match.
        Protocol => "protocol violation",
    }
}
