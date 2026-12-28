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
        /// Bounded SCSI maintenance command.
        Service{opcode:u8,tag:u8}=>"completion of SCSI command {opcode:#04x} on tag {tag}",
        /// Qualcomm inline engine self-test.
        Ice => "inline engine built-in self-test",
        /// Cleanup after an engine failure.
        IceCleanup => "inline engine cleanup",
        /// Exynos host reset has completed.
        HostReset => "UFS link and UniPro reset",
        /// Per-lane analogue calibration.
        PhyCalibration { lane: u8 } => "M-PHY lane {lane} calibration",
        /// PHY physical coding sublayer ready.
        Pcs => "QMP PCS ready",
        /// M-PHY TX FSM reports Hibern8 after HCE.
        TxHibern8 => "TX FSM to enter Hibern8",
        /// Optional bRefClkGatingWait attribute.
        ReferenceGating => "device reference clock gating delay",
        /// Cleanup after partially enabling a platform clock.
        ClockCleanup => "clock transition cleanup",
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
        /// Shared inline engine division out of range.
        SharedIce => "invalid shared ICE division",
        /// The link training configuration names another controller.
        PhyPairing(u8) => "QMP PHY does not serve host revision {}",
        /// Inconsistent rail assignment, voltage range or standby load.
        Supplies => "invalid UFS device supply profile",
        /// Restore the interrupted platform resource before another request.
        ResourcePending => "unfinished UFS platform operation",
        /// Recover incomplete votes or a settling interval before proceeding.
        SupplyPending => "unfinished UFS supply transition",
        /// The device must be active before entering a new low-power state.
        SupplyState => "invalid UFS supply state",
        /// Block Limits VPD discovery is still required for this LU.
        TransferLimits(u8)=>"ordinary I/O limits not probed on logical unit {}",
        /// Unrepresentable block request.
        Transfer(scsi::transfer::Error)=>"block request {:?}",
        /// The active selector changed before the requested write.
        BootSelection=>"boot LU selection changed since discovery",
        /// Inline encryption binding rejected before dispatch.
        Ice(qcom_ice::Invalid) => "inline binding {}",
        /// RTC is before its baseline or exceeds the 32-bit interval.
        Rtc=>"invalid UFS RTC interval",
        /// Caller selected a WriteBooster threshold outside 0..=10.
        FlushThreshold(u8)=>"WriteBooster threshold {} is outside 0..=10",
        /// Conflicting exception-event mask changes.
        EventMask=>"event mask sets and clears the same bit",
        /// Invalid RPMB request or transfer geometry.
        Rpmb(rpmb::Error)=>"RPMB request {}",
        /// Invalid UNMAP parameter list.
        Unmap(scsi::unmap::Error)=>"UNMAP request {:?}",
        /// Invalid logical-unit descriptor for this operation.
        Unit(u8)=>"invalid logical unit {:#04x}",
        /// Host and queue must agree on descriptor stride, units and nexus.
        DescriptorMode => "list descriptor format does not match controller",
        /// An Exynos task list needs an HCI vendor register handle.
        Nexus => "missing or unexpected nexus register mapping",
        /// The PRDT length field cannot describe this many entries.
        PrdtCapacity(u16) => "PRDT length cannot encode {} entries",
        /// Lane count, series or gear outside the PHY's capabilities.
        LinkLimits => "invalid M-PHY link limits",
        /// The selected link mode needs an explicit bus vote.
        Bandwidth => "missing UFS bandwidth row",
        /// Clock frequency that the hardware cannot encode.
        Clock(u32) => "unsupported clock rate {} Hz",
        /// A transition needs a particular link or controller state.
        LinkState => "wrong link state for clock or power change",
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
        /// Boot disabled or the requested boot LU is absent.
        Boot=>"requested boot LU unavailable",
        /// Write to a protected LU.
        WriteProtected(u8)=>"write protection on logical unit {}",
        /// The LU requires a protection format outside ordinary I/O.
        Protection(u8)=>"extended protection tuples on logical unit {}",
        /// The device lacks a suitable timestamp attribute.
        Timestamp=>"quad-word device timestamp unsupported",
        /// No active ICC level fits all three supplied current limits.
        Icc=>"no active ICC level within supply limits",
        /// No host support or provisioned WriteBooster buffer.
        WriteBooster=>"no WriteBooster buffer",
        /// WriteBooster buffer resizing unavailable.
        Resize=>"WriteBooster buffer resize unavailable",
        /// Optional vendor host-assisted collection unavailable.
        ManualGc=>"host-assisted garbage collection unavailable",
        /// Logical unit or VPD did not advertise writable UNMAP support.
        Discard(u8)=>"UNMAP on logical unit {}",
        /// The requested RPMB region is absent or uses advanced mode.
        Rpmb=>"legacy RPMB region unavailable",
        /// An optional inline engine was supplied on an unsupported host.
        Crypto => "inline encryption on this controller or transport",
        /// Unsupported inline engine properties.
        Ice(qcom_ice::Unsupported) => "inline engine {}",
        /// Unrecognised vendor interface.
        Revision(u32) => "unsupported host revision {:#x}",
        /// The M-PHY needs the same signalling class in both directions.
        PowerMode => "unsupported PA power mode",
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
        /// VCC, VCCQ or VCCQ2 failed (positions zero, one and two).
        Supply {index:usize,kind:hw::Kind} => "UFS device supply {index} failed with {kind:?}",
        /// Unknown bLUWriteProtect cannot establish a safe power policy.
        Protection {lun:u8,value:u8} => "invalid protection {value:#x} on logical unit {lun}",
        /// Live descriptors disagree with bNumberLU.
        SupplyUnits {expected:u8,found:u8} => "found {found} logical units, expected {expected}",
        /// Malformed boot descriptors or a missing active LU.
        BootConfiguration=>"invalid or ambiguous boot LU descriptors",
        /// The selector changed or failed to latch.
        BootReadback{requested:u8,observed:u8}=>"boot LU {requested} requested, {observed} selected",
        /// A relative RTC write may have completed. Establish a new baseline.
        RtcAmbiguous=>"uncertain relative RTC delivery",
        /// Invalid device attribute value.
        Attribute{idn:u8,value:u32}=>"attribute {idn:#04x} returned invalid value {value:#x}",
        /// The device reported an exhausted WriteBooster buffer.
        BoosterWorn=>"WriteBooster buffer lifetime exhausted",
        /// A stopped MCQ submission queue has an invalid hardware head pointer.
        SqHead(u32)=>"invalid MCQ SQ head {:#x}",
        /// Query response does not echo the issued task tag or query address.
        QueryEcho=>"inconsistent query response",
        /// READ CAPACITY(16) does not match the enabled unit descriptor.
        Capacity(u8)=>"capacity of logical unit {} disagrees with its descriptor",
        /// Returned page type, size or peripheral type is inconsistent.
        Vpd(u8)=>"malformed VPD page {:#04x}",
        /// SCSI maintenance command returned an error. Missing sense is 0xff.
        Scsi{status:u8,key:u8,asc:u8,ascq:u8}=>"SCSI status {status:#04x} sense {key:#04x} ASC/ASCQ {asc:#04x}/{ascq:#04x}",
        /// Unexpected response header, task tag, or transfer length.
        ServiceResponse=>"inconsistent UFS service response",
        /// Truncated or malformed report directory.
        LunReport(scsi::lun::ReportError)=>"REPORT LUNS response {:?}",
        /// Failed secure monitor, key provider or system register access.
        KeyService(hw::Kind)=>"storage key service {:?}",
        /// Firmware returned a nonzero status for an FMP control operation.
        Fmp{function:u32,status:u64}=>"FMP monitor {function:#x} status {status:#x}",
        /// HSI2 monitor disagrees with PRDT mode and master keys.
        KdnMode(u32)=>"unexpected KDN mode {:#x}",
        /// Inline engine register or self-test error.
        Ice(qcom_ice::Fault) => "inline engine {}",
        /// The controller did not accept general crypto enable.
        CryptoEnable => "HCE.CGE did not latch",
        /// The system controller failed to apply the coherence field.
        Coherence(hw::Kind)=>"HSI2 I/O coherence update failed ({:?})",
        /// A platform clock, reset or power request failed.
        Resource => "platform resource operation failed",
        /// UniPro PA granularity code outside the defined range.
        Granularity(u32) => "invalid PA granularity {}",
        /// M-PHY timing value outside the register width.
        Timing => "link timing outside its supported range",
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
        Busy => "required queue or slot is busy",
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
    /// Exynos reserves tag zero for device management and all others for SCSI.
    Nexus,
    /// The hardware limits each DMA entry to 4096 bytes.
    SegmentTooLarge,
    /// Unsupported encryption mode, keyslot or data unit geometry.
    Crypto,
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

/// Preserve surprise removal across key-provider and monitor boundaries.
pub(crate) fn key_service(e: impl hw::error::BusError) -> Error {
    match e.bus_kind() {
        hw::Kind::Gone => Error::Gone,
        kind => Fault::KeyService(kind).into(),
    }
}
