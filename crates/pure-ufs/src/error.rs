//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned
//! so the caller can decide between retrying, running the error handler
//! ([`crate::eh`]) and giving up; Linux makes those decisions in
//! `ufshcd_err_handler()`, `ufshcd_abort()` and `ufshcd_eh_host_reset_handler()`.

use pure_hw::{RingError, Timeout};

use crate::wire::desc::DescError;
use crate::wire::utrd::PrdtError;

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: the controller is no longer answering
    /// on the bus.
    ControllerGone,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The controller lacks something this driver needs.
    Unsupported(Unsupported),
    /// A UIC command completed with a nonzero configuration result code
    /// (`argument2 & MASK_UIC_COMMAND_RESULT`, [`crate::wire::uic::result`]).
    Uic {
        /// The UIC opcode.
        opcode: u8,
        /// The result code.
        result: u8,
    },
    /// A power-mode UIC command (hibernate enter/exit, `PA_PWRMODE`)
    /// finished with `HCS.UPMCRS` other than `PWR_LOCAL`
    /// (`ufshcd_uic_pwr_ctrl()`). The link is marked broken.
    PowerMode {
        /// The UIC opcode.
        opcode: u8,
        /// `HCS.UPMCRS`.
        upmcrs: u8,
    },
    /// The link is broken; only a reset brings it back (`-ENOLINK`).
    LinkBroken,
    /// Link startup succeeded but `HCS.DP` is clear: no device
    /// (`ufshcd_link_startup()`: "Device not present", `-ENXIO`).
    NoDevice,
    /// `HCE` did not read back 1 after three attempts
    /// (`ufshcd_hba_execute_hce()`: "Enabling the controller failed").
    EnableFailed,
    /// `UCRDY`, `UTRLRDY` or `UTMRLRDY` clear when the lists are started
    /// (`ufshcd_make_hba_operational()`: "Host controller not ready to
    /// process requests").
    NotReady {
        /// `HCS` as read.
        hcs: u32,
    },
    /// A device management or task management request completed with an
    /// Overall Command Status other than success (`> 0` returns of
    /// `ufshcd_exec_dev_cmd()`).
    Ocs {
        /// The OCS ([`crate::wire::utrd::ocs`]).
        ocs: u8,
    },
    /// A query response carried a nonzero response code
    /// ([`crate::wire::desc::query_result`]). `INVALID_IDN` is Linux's
    /// `-EOPNOTSUPP` and is never retried.
    Query {
        /// The query opcode.
        opcode: u8,
        /// The IDN.
        idn: u8,
        /// The response code.
        response: u8,
    },
    /// The device answered with a UPIU of the wrong kind
    /// (`ufshcd_dev_cmd_completion()`: "unexpected response"; a REJECT
    /// UPIU is reported here too).
    UnexpectedResponse {
        /// The transaction code received.
        transaction_code: u8,
    },
    /// The device did not clear `fDeviceInit` within the bound
    /// (`ufshcd_complete_dev_init()`: `-EBUSY`).
    DeviceInitPending,
    /// A descriptor read back failed its header checks.
    Descriptor(DescError),
    /// A task management function completed with a service response other
    /// than the one wanted.
    TaskManagement {
        /// The function.
        function: u8,
        /// The service response ([`crate::wire::upiu::tm_response`]).
        response: u8,
    },
    /// Every tag (or task management slot) is in use.
    Busy,
    /// Issuing a request failed.
    Issue(IssueError),
    /// The controller is in the error state: recovery failed
    /// (`UFSHCD_STATE_ERROR`).
    Dead,
}

/// What a timed-out wait was for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `HCE` to read back 1 after enabling (`ufshcd_hba_execute_hce()`).
    HceEnable,
    /// `HCE` to read back 0 (`ufshcd_hba_stop()`).
    HceDisable,
    /// `HCS.UCRDY` before dispatching a UIC command
    /// (`ufshcd_ready_for_uic_cmd()`).
    UicReady,
    /// `IS.UCCS` for a UIC command (`ufshcd_wait_for_uic_cmd()`).
    UicCompletion {
        /// The opcode.
        opcode: u8,
    },
    /// `IS.UPMS`/`UHES`/`UHXS` for a power-mode UIC command
    /// (`ufshcd_uic_pwr_ctrl()`).
    PowerModeChange {
        /// The opcode.
        opcode: u8,
    },
    /// A device management request's completion (NOP OUT or query).
    DeviceCommand {
        /// The UPIU transaction code sent.
        transaction_code: u8,
    },
    /// `fDeviceInit` to read back 0.
    DeviceInit,
    /// A task management request's completion (`TM_CMD_TIMEOUT`).
    TaskManagement {
        /// The function.
        function: u8,
    },
    /// A transfer slot's doorbell bit to clear after `UTRLCLR`
    /// (`ufshcd_clear_cmd()`).
    ClearTransfer {
        /// The tag.
        tag: u8,
    },
    /// A task slot's doorbell bit to clear after `UTMRLCLR`
    /// (`ufshcd_clear_tm_cmd()`).
    ClearTask {
        /// The slot.
        slot: u8,
    },
    /// `SQRTS.STS` after `SQ_STOP` / clear after `SQ_START`
    /// (`ufshcd_mcq_sq_stop()`/`_start()`).
    SqRunState {
        /// The hardware queue.
        queue: u8,
    },
    /// `SQRTS.CUS` after `SQ_ICU` (`ufshcd_mcq_sq_cleanup()`).
    SqCleanup {
        /// The hardware queue.
        queue: u8,
    },
}

/// Controller properties this driver cannot work with.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// Legacy single-doorbell mode was removed (`CAP.LSDBS`) and MCQ was
    /// not configured.
    LegacyDoorbell,
    /// MCQ was asked for but the controller does not advertise it, or the
    /// board has no operation/runtime register layout for it.
    Mcq,
    /// More hardware queues than `MCQCAP.MAXQ + 1`.
    Queues {
        /// What the controller offers.
        max: u32,
    },
    /// A buffer above 4 GiB and no `CAP.64AS`.
    AddressWidth,
    /// The link reports lanes Linux refuses (`ufshcd_get_max_pwr_mode()`:
    /// zero, more than two, or asymmetric).
    Lanes {
        /// `PA_CONNECTEDRXDATALANES`.
        rx: u32,
        /// `PA_CONNECTEDTXDATALANES`.
        tx: u32,
    },
    /// Neither an HS nor a PWM gear is reported.
    Gear,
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
    /// A buffer's bus address is not aligned as the spec requires.
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// A tag count / queue depth outside what the controller allows.
    Depth {
        /// Requested.
        depth: u32,
        /// Largest allowed.
        max: u32,
    },
    /// A tag range that leaves the 8-bit tag space.
    TagRange {
        /// First tag.
        base: u32,
        /// Tags.
        depth: u32,
    },
    /// A descriptor buffer length outside `2..=255`
    /// (`__ufshcd_query_descriptor()`: "descriptor buffer size out of range").
    DescriptorLength(usize),
    /// A hardware queue index past `MCQCAP.MAXQ`.
    Queue(u8),
}

/// Why a request could not be issued (data path).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IssueError {
    /// The tag is outside the queue's range.
    TagOutOfRange,
    /// The tag was not reserved.
    NotReserved,
    /// The tag is already issued.
    TagBusy,
    /// The lists are not running (before `make_operational`, after a stop).
    NotRunning,
    /// More segments than the command descriptor's PRDT holds.
    TooManySegments,
    /// A segment cannot be a PRDT entry.
    Segment(PrdtError),
    /// A query data segment longer than the command area holds.
    DataTooLong,
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}
impl From<Unsupported> for Error {
    fn from(e: Unsupported) -> Self {
        Error::Unsupported(e)
    }
}
impl From<IssueError> for Error {
    fn from(e: IssueError) -> Self {
        Error::Issue(e)
    }
}
impl From<DescError> for Error {
    fn from(e: DescError) -> Self {
        Error::Descriptor(e)
    }
}
impl From<PrdtError> for IssueError {
    fn from(e: PrdtError) -> Self {
        IssueError::Segment(e)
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
    /// Linux's `-EOPNOTSUPP` for a query (`QUERY_RESULT_INVALID_IDN`): the
    /// retry loops stop on it.
    #[inline]
    #[must_use]
    pub const fn is_query_unsupported(&self) -> bool {
        matches!(self, Error::Query { response, .. } if *response == crate::wire::desc::query_result::INVALID_IDN)
    }
    /// Is this a timeout?
    #[inline]
    #[must_use]
    pub const fn is_timeout(&self) -> bool {
        matches!(self, Error::Timeout { .. })
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => {
                f.write_str("controller not responding (register reads all ones)")
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(u) => write!(f, "unsupported controller property: {u:?}"),
            Error::Uic { opcode, result } => {
                write!(
                    f,
                    "UIC command {opcode:#04x} failed with result {result:#04x}"
                )
            }
            Error::PowerMode { opcode, upmcrs } => {
                write!(
                    f,
                    "power mode UIC command {opcode:#04x} failed, UPMCRS {upmcrs:#x}"
                )
            }
            Error::LinkBroken => f.write_str("link is broken"),
            Error::NoDevice => f.write_str("no device present after link startup"),
            Error::EnableFailed => f.write_str("enabling the controller failed"),
            Error::NotReady { hcs } => {
                write!(
                    f,
                    "host controller not ready to process requests (HCS {hcs:#x})"
                )
            }
            Error::Ocs { ocs } => write!(f, "{}", crate::wire::utrd::ocs::name(*ocs)),
            Error::Query {
                opcode,
                idn,
                response,
            } => write!(
                f,
                "query opcode {opcode:#x} idn {idn:#x} failed with response {response:#04x}"
            ),
            Error::UnexpectedResponse { transaction_code } => {
                write!(f, "unexpected response UPIU {transaction_code:#04x}")
            }
            Error::DeviceInitPending => f.write_str("fDeviceInit was not cleared by the device"),
            Error::Descriptor(d) => write!(f, "bad descriptor: {d:?}"),
            Error::TaskManagement { function, response } => write!(
                f,
                "task management function {function:#04x} answered {response:#04x}"
            ),
            Error::Busy => f.write_str("no free tag"),
            Error::Issue(e) => write!(f, "issue failed: {e:?}"),
            Error::Dead => f.write_str("controller in error state"),
        }
    }
}

impl core::error::Error for Error {}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::HceEnable => f.write_str("HCE to set (controller enable)"),
            Wait::HceDisable => f.write_str("HCE to clear (controller stop)"),
            Wait::UicReady => f.write_str("HCS.UCRDY"),
            Wait::UicCompletion { opcode } => write!(f, "completion of UIC command {opcode:#04x}"),
            Wait::PowerModeChange { opcode } => {
                write!(f, "power mode status for UIC command {opcode:#04x}")
            }
            Wait::DeviceCommand { transaction_code } => {
                write!(f, "device management request {transaction_code:#04x}")
            }
            Wait::DeviceInit => f.write_str("fDeviceInit to clear"),
            Wait::TaskManagement { function } => {
                write!(f, "task management function {function:#04x}")
            }
            Wait::ClearTransfer { tag } => write!(f, "UTRLDBR bit {tag} to clear"),
            Wait::ClearTask { slot } => write!(f, "UTMRLDBR bit {slot} to clear"),
            Wait::SqRunState { queue } => write!(f, "SQRTS.STS of queue {queue}"),
            Wait::SqCleanup { queue } => write!(f, "SQRTS.CUS of queue {queue}"),
        }
    }
}
