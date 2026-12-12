//! Everything that can go wrong, as data: `hw::Error` over this crate's
//! vocabulary. `Gone` is a BAR0 read of all ones; `Device` is a [`Fault`]
//! the firmware or the hardware reported: an HWRM status (Linux
//! `__hwrm_to_stderr()`, kept as the status instead of an errno), a
//! malformed response, an unhealthy firmware, or a completion naming
//! something the driver never posted.

use hw::RingError;

use crate::ctrl::State;
use crate::wire::HwrmErr;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// An HWRM response's length and sequence number (`__hwrm_send()`'s
        /// "Error (timeout: %u) msg {0x%x 0x%x} len:%d").
        Response { req_type: u16 } => "HWRM response to request {req_type:#x}",
        /// The valid byte at the end of a response
        /// (`HWRM_VALID_BIT_DELAY_USEC`).
        ValidBit { req_type: u16 } => "valid byte of the response to request {req_type:#x}",
        /// The firmware answering VER_GET after a reset
        /// (`BNXT_FW_RESET_STATE_POLL_FW`).
        FwReady => "firmware to answer after a reset",
        /// A teardown command whose result Linux ignores.
        Teardown { req_type: u16 } => "teardown request {req_type:#x}",
        /// A best-effort query whose failure Linux only warns about.
        Optional { req_type: u16 } => "optional request {req_type:#x}",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A ring size outside what the device or this driver allows.
        RingSize { log: u8, max: u8 } => "ring of 2^{log} entries, at most 2^{max}",
        /// The operation is not legal in this state.
        NotReady { state: State } => "device is {state:?}",
        /// A command is outstanding on the channel.
        Busy => "an HWRM command is outstanding",
        /// No command is outstanding to poll.
        Idle => "no HWRM command outstanding",
        /// A request longer than the firmware takes.
        RequestTooLong { len: usize, max: usize } => "request of {len} bytes, firmware takes {max}",
        /// A ring was used before the device allocated it.
        NotAllocated => "ring not allocated on the device",
        /// A ring is already allocated.
        Allocated => "ring already allocated",
        /// P5 rings complete through a notification queue, which was not given.
        NoNq => "P5 completion rings need a notification queue",
        /// A send with no buffers, or more than one send can carry.
        Segments { count: usize } => "{count} buffers in one send",
        /// Aggregation buffers of the last packet were not taken.
        AggPending { left: u8 } => "{left} aggregation buffers not taken",
        /// P5 and later firmware keeps contexts in host memory and no
        /// arena was given ([`Controller::set_context_memory`](crate::Controller::set_context_memory)).
        NoContextMemory => "the firmware needs context memory and none was given",
    }

    /// What this driver does not do.
    pub enum Unsupported {
        /// A firmware register in a space this driver cannot reach from
        /// BAR0 (PCI configuration space or BAR1).
        RegSpace { loc: u32 } => "firmware register {loc:#x} outside BAR0 and GRC",
        /// The health registers need two GRC windows (Linux `-ERANGE`).
        GrcWindows => "health registers span two GRC windows",
        /// A reset the co-processor performs (`ERROR_RECOVERY_QCFG_RESP_FLAGS_CO_CPU`,
        /// through the KONG channel).
        CoCpuReset => "co-processor reset through KONG",
        /// The port has no CoS queue (`max_configurable_queues` zero).
        NoQueues => "port reports no CoS queues",
        /// A reset sequence of 16 or more steps (Linux `-EINVAL`).
        ResetSteps { count: u8 } => "reset sequence of {count} steps",
    }

    /// What the device reported.
    pub enum Fault {
        /// The firmware failed a command (`error_code`).
        Hwrm { req_type: u16, code: HwrmErr } => "HWRM request {req_type:#x} failed: {code}",
        /// A response with an impossible length.
        ResponseLen { req_type: u16, len: u16 } => "HWRM response to {req_type:#x} of {len} bytes",
        /// The firmware status register says unhealthy during a command
        /// (`hwrm_wait_must_abort()`).
        FwUnhealthy { status: u32 } => "firmware status {status:#x}",
        /// A TX completion for a slot with nothing outstanding.
        TxCompletion { slot: u16 } => "TX completion for slot {slot} not outstanding",
        /// An RX completion for a slot other than the next posted one
        /// ("RX cons %x != expected cons %x").
        RxOpaque { got: u32, want: u16 } => "RX completion for slot {got}, expected {want}",
        /// A completion of a type the ring cannot carry.
        CompletionType { kind: u8 } => "unexpected completion type {kind:#x}",
        /// The firmware's backing-store capabilities for a context type
        /// leave nothing Linux can configure (`bnxt_setup_ctxm_pg_tbls()`
        /// `-EINVAL`: no entry size, no entries, or more than a two-level
        /// table reaches).
        ContextCaps { ctx_type: u16 } => "unusable backing-store capabilities for context type {ctx_type:#x}",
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
