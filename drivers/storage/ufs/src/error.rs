//! Everything that can go wrong, as data.
//!
//! The driver never panics on device behaviour. Every failure is returned
//! so the caller can decide between retrying, running the error handler
//! ([`crate::eh`]) and giving up; Linux makes those decisions in
//! `ufshcd_err_handler()`, `ufshcd_abort()` and `ufshcd_eh_host_reset_handler()`.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: `Timeout`,
//! `Gone` (a register read all ones), `Invalid`, `Unsupported`, and
//! `Device(Fault)` for what the controller or the device reported.

use hw::RingError;

use crate::wire::desc::{DescError, query_result};
use crate::wire::utrd::PrdtError;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// `HCE` to read back 1 after enabling (`ufshcd_hba_execute_hce()`).
        HceEnable => "HCE to set (controller enable)",
        /// `HCE` to read back 0 (`ufshcd_hba_stop()`).
        HceDisable => "HCE to clear (controller stop)",
        /// `HCS.UCRDY` before dispatching a UIC command
        /// (`ufshcd_ready_for_uic_cmd()`).
        UicReady => "HCS.UCRDY",
        /// `IS.UCCS` for a UIC command (`ufshcd_wait_for_uic_cmd()`).
        UicCompletion { opcode: u8 } => "completion of UIC command {opcode:#04x}",
        /// `IS.UPMS`/`UHES`/`UHXS` for a power-mode UIC command
        /// (`ufshcd_uic_pwr_ctrl()`).
        PowerModeChange { opcode: u8 } => "power mode status for UIC command {opcode:#04x}",
        /// A device management request's completion (NOP OUT or query).
        DeviceCommand { transaction_code: u8 } => "device management request {transaction_code:#04x}",
        /// `fDeviceInit` to read back 0.
        DeviceInit => "fDeviceInit to clear",
        /// A task management request's completion (`TM_CMD_TIMEOUT`).
        TaskManagement { function: u8 } => "task management function {function:#04x}",
        /// A transfer slot's doorbell bit to clear after `UTRLCLR`
        /// (`ufshcd_clear_cmd()`).
        ClearTransfer { tag: u8 } => "UTRLDBR bit {tag} to clear",
        /// A task slot's doorbell bit to clear after `UTMRLCLR`
        /// (`ufshcd_clear_tm_cmd()`).
        ClearTask { slot: u8 } => "UTMRLDBR bit {slot} to clear",
        /// `SQRTS.STS` after `SQ_STOP` / clear after `SQ_START`
        /// (`ufshcd_mcq_sq_stop()`/`_start()`).
        SqRunState { queue: u8 } => "SQRTS.STS of queue {queue}",
        /// `SQRTS.CUS` after `SQ_ICU` (`ufshcd_mcq_sq_cleanup()`).
        SqCleanup { queue: u8 } => "SQRTS.CUS of queue {queue}",
        /// A result Linux discards (`hw::ignore`): a power-mode `DME_SET`.
        DmeSet => "a DME_SET whose result Linux ignores",
        /// A result Linux discards: disabling `TX_LCC_ENABLE` before link
        /// startup (`ufs_intel_link_startup_notify()`).
        LccDisable => "a TX_LCC disable whose result Linux ignores",
    }
    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not aligned to {align} bytes",
        /// A tag count / queue depth outside what the controller allows.
        Depth { depth: u32, max: u32 } => "depth {depth} outside 1..={max}",
        /// A tag range that leaves the 8-bit tag space.
        TagRange { base: u32, depth: u32 } => "tags {base}+{depth} leave the 8-bit tag space",
        /// A descriptor buffer length outside `2..=255`
        /// (`__ufshcd_query_descriptor()`: "descriptor buffer size out of range").
        DescriptorLength(usize) => "descriptor length {} outside 2..=255",
        /// A hardware queue index past `MCQCAP.MAXQ`.
        Queue(u8) => "no hardware queue {}",
    }
    /// Controller properties this driver cannot work with.
    pub enum Unsupported {
        /// Legacy single-doorbell mode was removed (`CAP.LSDBS`) and MCQ was
        /// not configured.
        LegacyDoorbell => "legacy single-doorbell mode (removed by CAP.LSDBS)",
        /// MCQ was asked for but the controller does not advertise it, or the
        /// board has no operation/runtime register layout for it.
        Mcq => "MCQ on this controller or board",
        /// More hardware queues than `MCQCAP.MAXQ + 1`.
        Queues { max: u32 } => "more than {max} hardware queues",
        /// A buffer above 4 GiB and no `CAP.64AS`.
        AddressWidth => "memory above 4 GiB without CAP.64AS",
        /// The link reports lanes Linux refuses (`ufshcd_get_max_pwr_mode()`:
        /// zero, more than two, or asymmetric).
        Lanes { rx: u32, tx: u32 } => "lanes rx {rx} tx {tx}",
        /// Neither an HS nor a PWM gear is reported.
        Gear => "a link with neither HS nor PWM gears",
    }
    /// What the controller or the device reported.
    pub enum Fault {
        /// A UIC command completed with a nonzero configuration result code
        /// (`argument2 & MASK_UIC_COMMAND_RESULT`, [`crate::wire::uic::result`]).
        Uic { opcode: u8, result: u8 } => "UIC command {opcode:#04x} failed with result {result:#04x}",
        /// A power-mode UIC command (hibernate enter/exit, `PA_PWRMODE`)
        /// finished with `HCS.UPMCRS` other than `PWR_LOCAL`
        /// (`ufshcd_uic_pwr_ctrl()`). The link is marked broken.
        PowerMode { opcode: u8, upmcrs: u8 } => "power mode UIC command {opcode:#04x} failed, UPMCRS {upmcrs:#x}",
        /// The link is broken; only a reset brings it back (`-ENOLINK`).
        LinkBroken => "link is broken",
        /// Link startup succeeded but `HCS.DP` is clear: no device
        /// (`ufshcd_link_startup()`: "Device not present", `-ENXIO`).
        NoDevice => "no device present after link startup",
        /// `HCE` did not read back 1 after every attempt
        /// (`ufshcd_hba_execute_hce()`: "Enabling the controller failed").
        EnableFailed => "enabling the controller failed",
        /// `UCRDY`, `UTRLRDY` or `UTMRLRDY` clear when the lists are started
        /// (`ufshcd_make_hba_operational()`: "Host controller not ready to
        /// process requests").
        NotReady { hcs: u32 } => "host controller not ready to process requests (HCS {hcs:#x})",
        /// A device management or task management request completed with an
        /// Overall Command Status other than success (`> 0` returns of
        /// `ufshcd_exec_dev_cmd()`; [`crate::wire::utrd::ocs`]).
        Ocs { ocs: u8 } => "overall command status {ocs:#x}",
        /// A query response carried a nonzero response code
        /// ([`crate::wire::desc::query_result`]). `INVALID_IDN` is Linux's
        /// `-EOPNOTSUPP` and is never retried.
        Query { opcode: u8, idn: u8, response: u8 } => "query opcode {opcode:#x} idn {idn:#x} failed with response {response:#04x}",
        /// The device answered with a UPIU of the wrong kind
        /// (`ufshcd_dev_cmd_completion()`: "unexpected response"; a REJECT
        /// UPIU is reported here too).
        UnexpectedResponse { transaction_code: u8 } => "unexpected response UPIU {transaction_code:#04x}",
        /// The device did not clear `fDeviceInit` within the bound
        /// (`ufshcd_complete_dev_init()`: `-EBUSY`).
        DeviceInitPending => "fDeviceInit was not cleared by the device",
        /// A descriptor read back failed its header checks.
        Descriptor(DescError) => "bad descriptor: {:?}",
        /// A task management function completed with a service response other
        /// than the one wanted.
        TaskManagement { function: u8, response: u8 } => "task management function {function:#04x} answered {response:#04x}",
        /// Every tag (or task management slot) is in use, or the device kept
        /// a command pending through every QUERY TASK poll.
        Busy => "no free tag",
        /// Issuing a request failed.
        Issue(IssueError) => "issue failed: {:?}",
        /// The controller is in the error state: recovery failed
        /// (`UFSHCD_STATE_ERROR`).
        Dead => "controller in error state",
    }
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

impl From<IssueError> for Error {
    #[inline]
    fn from(e: IssueError) -> Self {
        Fault::Issue(e).into()
    }
}
impl From<DescError> for Error {
    #[inline]
    fn from(e: DescError) -> Self {
        Fault::Descriptor(e).into()
    }
}
impl From<PrdtError> for IssueError {
    #[inline]
    fn from(e: PrdtError) -> Self {
        IssueError::Segment(e)
    }
}
impl From<RingError> for Invalid {
    #[inline]
    fn from(e: RingError) -> Self {
        match e {
            RingError::TooSmall { need, have } => Invalid::BufferTooSmall { need, have },
            RingError::Misaligned { align } => Invalid::BufferMisaligned { align },
        }
    }
}

/// Linux's `-EOPNOTSUPP` for a query (`QUERY_RESULT_INVALID_IDN`): the
/// retry loops stop on it.
#[inline]
#[must_use]
pub const fn is_query_unsupported(e: &Error) -> bool {
    matches!(e, Error::Device(Fault::Query { response, .. }) if *response == query_result::INVALID_IDN)
}
