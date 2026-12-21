//! Everything that can go wrong, as data.
//!
//! The driver never panics on device or card behaviour. Linux's SDHCI and
//! MMC core report `-ETIMEDOUT`, `-EILSEQ`, `-EIO`, `-ENOMEDIUM`,
//! `-EBADMSG`, `-EINVAL`, `-EOPNOTSUPP`; here each has a variant that
//! says what was being done, so the caller can retry, re-tune, re-init or
//! give up as Linux's block layer would.
//!
//! [`Error`] is `hw::Error` over this crate's vocabulary: a timed-out wait
//! ([`Wait`]), the controller gone (`Error::Gone`: a register read all
//! ones, `sdhci_irq`'s `intmask == 0xffffffff`), a rejected argument
//! ([`Invalid`]), something not implemented ([`Unsupported`]), or a fault
//! the controller or the card reported ([`Fault`]).

use crate::wire::CardStatus;

hw::errors! {
    /// What a timed-out wait was for.
    pub enum Wait {
        /// CQHCI acknowledged halt or resume.
        QueueHalt { halted: bool } => "CQHCI HALT = {halted}",
        /// CQHCI cleared all host tasks.
        QueueClear => "CQHCI clear all tasks",
        /// Waiting for a task completion.
        QueueTask { pending: u32 } => "CQHCI completion in mask {pending:#010x}",
        /// Self-test of the optional inline engine.
        Ice => "CQHCI inline self-test",
        /// Best-effort cleanup after failed queue enable.
        QueueCleanup => "CQHCI rollback",
        /// Best-effort CMD12 before discard-all.
        QueueStop => "CQHCI stop transmission",
        /// MSM power interrupt after POWER_CONTROL, HOST_CONTROL2 or RESET_ALL.
        PowerRequest { bits: u32 } => "MSM power request {bits:#04x}",
        /// The W1C status crossing the vendor power clock domain.
        PowerClear { bits: u32 } => "MSM power interrupt {bits:#04x} to clear",
        /// The internal DLL is producing a locked clock.
        DllLock => "MSM DLL lock",
        /// DLL output changed state between phase writes.
        DllOutput { enabled: bool } => "MSM DLL CK_OUT_EN = {enabled}",
        /// The HS400 calibration completed.
        DdrLock => "MSM DDR DLL lock",
        /// A `SOFTWARE_RESET` bit to clear (`sdhci_reset`: "Reset 0x%x never
        /// completed", 100 ms).
        ResetClear { mask: u8 } => "SOFTWARE_RESET {mask:#04x} to clear",
        /// `CLOCK_CONTROL.INT_STABLE` after enabling the internal clock
        /// (`sdhci_enable_clk`: "Internal clock never stabilised", 150 ms).
        InternalClockStable => "CLOCK_CONTROL.INT_STABLE",
        /// `INT_STABLE` after enabling the PLL in v4 mode ("PLL clock never
        /// stabilised", 150 ms).
        PllStable => "CLOCK_CONTROL.INT_STABLE after PLL enable",
        /// `PRESENT_STATE` inhibit bits to clear (`sdhci_send_command_retry`:
        /// "Controller never released inhibit bit(s)", ~10 ms).
        Inhibit => "PRESENT_STATE inhibit bits to clear",
        /// The command-complete or error interrupt (`sdhci_timeout_timer`).
        CommandComplete => "command complete interrupt",
        /// The transfer-complete or error interrupt (`sdhci_timeout_data_timer`).
        TransferComplete => "transfer complete interrupt",
        /// Buffer Read Ready after a tuning command (`sdhci_send_tuning`,
        /// 50 ms: "Tuning timeout, falling back to fixed sampling clock").
        TuningBufferReady => "Buffer Read Ready after the tuning command",
        /// `CMD13` or DAT0 to report the card ready (`__mmc_poll_for_busy`:
        /// "Card stuck being busy!").
        CardReady => "the card to leave the programming state",
        /// The card's power-up bit in ACMD41 / CMD1 (`mmc_send_app_op_cond`
        /// 2 s, `mmc_send_op_cond` 1 s).
        OpCond => "the card's power-up bit (ACMD41/CMD1)",
        /// `HOST_CONTROL2.VDD_180` to follow a signal voltage switch
        /// (`sdhci_start_signal_voltage_switch`, 5 ms).
        SignalVoltage => "HOST_CONTROL2.VDD_180 to settle",
        /// `PRESENT_STATE.CD_STABLE` after a reset (`amd_sdhci_reset`).
        CardDetectStable => "PRESENT_STATE.CD_STABLE",
        /// The CMD12 that ends an aborted HS200 tuning
        /// (`mmc_send_abort_tuning`, whose result Linux ignores).
        AbortTuning => "the CMD12 that aborts tuning",
        /// CMD8 during SD attach (`mmc_attach_sd` ignores its result: a
        /// v1.x card does not answer it).
        IfCond => "the CMD8 (SEND_IF_COND) response",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A data tag exceeds the card depth or collides with direct commands.
        QueueTag(u8) => "invalid command queue tag {}",
        /// Queue mode cannot accept this operation.
        QueueState => "invalid queue state",
        /// Zero or excessive transfer descriptors per tag.
        QueueCapacity => "invalid descriptor count per CQHCI tag",
        /// Write-only options on a read, or unsupported flag bits.
        QueueFlags => "invalid command queue flags",
        /// Encryption metadata must fit the CQHCI descriptor and host profile.
        Ice(qcom_ice::Invalid) => "inline request {}",
        /// The byte index cannot be encoded in MMC_SWITCH.
        ExtCsdField(usize) => "invalid EXT_CSD switch index {}",
        /// An invalid card-supply bit or a change of VDD without powering down.
        Vdd(u8) => "invalid VDD selection {}",
        /// Inconsistent VDD or VDD_IO voltage and load profile.
        Supplies => "invalid SDCC supply profile",
        /// Finish an interrupted SDCC power handshake before continuing.
        PowerPending => "unfinished SDCC power request",
        /// Repair an interrupted SDCC rate, interconnect or FIFO change.
        ClockPending => "unfinished SDCC clock request",
        /// The host clock is gated or restoration has not completed.
        ClockInactive => "SDCC clock is stopped or unstable",
        /// A bus transition was rejected. Reset the host before reuse.
        PowerReset => "SDCC bus power requires reset",
        /// Invalid authenticated partition frame request.
        Rpmb(rpmb::Error) => "RPMB request {}",
        /// A partition switch is unfinished or could not be confirmed.
        PartitionState => "eMMC partition must be restored before user I/O",
        /// The command path is suspended or a power operation was interrupted.
        CardPower => "card power transition required",
        /// Card state disagrees with the active host configuration.
        CardState => "card timing, width or clock does not match active host",
        /// No tuned HS200 phase for this HS400 transition.
        TuningRequired => "tune HS200 before entering HS400",
        /// A buffer is too short for its purpose.
        BufferTooSmall { need: usize, have: usize } => "buffer too small: need {need} bytes, have {have}",
        /// A buffer's bus address is not aligned as the spec requires.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A DMA interval extends beyond the controller's address width.
        DmaRange => "DMA range exceeds address width",
        /// A segment address is not 4-byte aligned (`SDHCI_ADMA2_ALIGN`,
        /// `SDHCI_QUIRK_32BIT_DMA_ADDR`); Linux bounces, this driver cannot.
        SegmentMisaligned => "segment address not 4-byte aligned",
        /// A segment length is not a multiple of 4 and the controller needs
        /// that (`SDHCI_QUIRK_32BIT_ADMA_SIZE` / `32BIT_DMA_SIZE`).
        SegmentLength => "segment length not a multiple of 4",
        /// No bytes to transfer.
        NoSegments => "no data segments",
        /// More segments than `SDHCI_MAX_SEGS`, or more than one for SDMA.
        TooManySegments { count: usize, max: usize } => "{count} segments, at most {max} allowed",
        /// The segments do not add up to `blksz * blocks`.
        SegmentsMismatch { need: u64, have: u64 } => "segments supply {have} bytes, blocks need {need}",
        /// Block size zero, above the controller's maximum, or block count
        /// zero / above 65535 / above 1 with `SDHCI_QUIRK_NO_MULTIBLOCK`
        /// (`sdhci_initialize_data`'s `BUG_ON`s and `mmc->max_blk_*`).
        BlockGeometry { blksz: u16, blocks: u16 } => "bad block geometry: {blocks} x {blksz} bytes",
        /// A request while another is in flight.
        Busy => "a request is already in flight",
        /// A clock request of zero where the card needs one, or a frequency
        /// the host cannot divide down to.
        Clock(u32) => "clock {} Hz not programmable",
        /// A bus width the host or card cannot do.
        BusWidth => "bus width not available",
        /// A block address beyond the card's capacity.
        Address => "block address beyond capacity",
        /// The erase range is empty or not aligned as the spec requires.
        EraseRange => "bad erase range",
    }

    /// What this driver does not implement or the device does not offer.
    pub enum Unsupported {
        /// No such provisioned or accessible partition.
        Partition => "eMMC partition unavailable",
        /// Host or selected card cannot queue block requests.
        CommandQueue => "command queuing unavailable",
        /// Retained sleep requires a fixed eMMC with a sleep timeout.
        Sleep => "card sleep unavailable",
        /// The eMMC cache is disabled.
        Cache => "eMMC cache disabled",
        /// Host or registered queue lacks inline encryption.
        Crypto => "CQHCI encryption unavailable",
        /// The inline engine rejected this host configuration.
        Ice(qcom_ice::Unsupported) => "inline engine {}",
        /// The legacy MCI or CDC layout needs a different driver.
        CoreVersion(u32) => "unsupported SDCC core revision {:#x}",
        /// The requested high-speed bus mode is unavailable.
        Timing => "unsupported timing for this card, host or bus width",
        /// No card hardware reset line was declared.
        CardReset => "card reset unavailable",
        /// The controller version is above 4.20 ("Unknown controller
        /// version"), or below 1.00's layout.
        Version(u8) => "unknown controller version {}",
        /// The capabilities give no base clock and the caller supplied none
        /// ("Hardware doesn't specify base clock frequency").
        NoBaseClock => "hardware doesn't specify base clock frequency",
        /// The capabilities give no timeout clock and the caller supplied
        /// none ("Hardware doesn't specify timeout clock frequency").
        NoTimeoutClock => "hardware doesn't specify timeout clock frequency",
        /// The capabilities report no supply voltage ("Hardware doesn't
        /// report any support voltages").
        NoVoltages => "hardware doesn't report any support voltages",
        /// DMA was requested but the controller has none the driver can use.
        NoDma => "no usable DMA engine",
        /// The card did not answer ACMD41 or CMD1: not an SD card / not an
        /// eMMC device (SDIO is not implemented).
        NotThisCardType => "card does not answer this init sequence",
        /// The card is write protected (`mmc_card_set_readonly`) and a
        /// write was requested.
        ReadOnly => "card is write protected",
        /// The card has no erase command class or erase size.
        NoErase => "card cannot erase",
        /// A signal voltage the host cannot drive (`SDHCI_SIGNALING_*`).
        SignalVoltage => "host cannot drive that signal voltage",
        /// SDIO.
        Sdio => "SDIO is not implemented",
    }

    /// What the controller or the card reported.
    pub enum Fault {
        /// A queue error interrupt, with raw host status, CQIS and CQTERRI.
        Queue { host: u32, status: u32, info: u32 } => "CQHCI error host {host:#010x} IS {status:#010x} TERRI {info:#010x}",
        /// CQHCI did not accept the requested configuration.
        QueueConfig => "CQHCI rejected configuration",
        /// Self-test or fuse failure.
        Ice(qcom_ice::Fault) => "inline engine {}",
        /// Caller-supplied clock, regulator, pin, reset or bandwidth operation failed.
        Resource => "slot resource operation failed",
        /// A regulator vote failed. Index zero is VDD, one is VDD_IO.
        Supply { index: u8, kind: hw::Kind } => "SDCC supply {index} failed with {kind:?}",
        /// SD CMD6 failed to confirm the requested function.
        SwitchRejected { group: u8, value: u8 } => "SD switch rejected function {value} in group {group}",
        /// Contradictory or unsolicited vendor power requests.
        PowerRequest(u32) => "invalid MSM power request {:#x}",
        /// No card in the slot (`sdhci_present_error`: `-ENOMEDIUM`), or the
        /// card left during the request (`sdhci_card_event`: "Card removed
        /// during transfer!").
        NoCard => "no card present",
        /// A saved EXT_CSD field changed in retained sleep.
        Retention => "eMMC lost retained settings",
        /// The powered card was replaced or identity changed during suspend.
        CardChanged => "card changed",
        /// The command failed (`cmd->error`).
        Command(CmdError) => "command error: {}",
        /// The data transfer failed (`data->error`).
        Data(DataError) => "data error: {}",
        /// The card answered with error bits in R1 (`R1_STATUS(status)`;
        /// `mmc_switch_status_error`'s `-EBADMSG` on `R1_SWITCH_ERROR`).
        CardStatus(CardStatus) => "card status error bits {}",
        /// CMD8's echoed pattern did not match (`__mmc_send_if_cond`: `-EIO`).
        IfCondMismatch => "CMD8 check pattern mismatch",
        /// The card and host share no voltage (`mmc_select_voltage`: "no
        /// support for card's volts", `-EINVAL`).
        NoCommonVoltage => "no support for card's voltages",
        /// The card's CSD, CID, SCR or EXT_CSD is not one the decoders know.
        BadRegister(BadRegister) => "unrecognised {} contents",
        /// The 1.8 V or 3.3 V signal voltage did not follow `VDD_180`
        /// (`sdhci_start_signal_voltage_switch`: "regulator output did not
        /// become stable", `-EAGAIN`); the caller retries without UHS as
        /// `mmc_sd_get_cid` does.
        VoltageSwitchFailed => "signal voltage switch failed",
        /// Tuning failed after every attempt (`__sdhci_execute_tuning`:
        /// "Tuning failed, falling back to fixed sampling clock").
        TuningFailed => "tuning failed",
    }
}

impl From<CmdError> for Error {
    #[inline]
    fn from(e: CmdError) -> Self {
        Fault::Command(e).into()
    }
}

impl From<DataError> for Error {
    #[inline]
    fn from(e: DataError) -> Self {
        Fault::Data(e).into()
    }
}

/// Linux's `-EILSEQ`: a CRC-class error that a re-tune may fix
/// (`mmc_retune_needed` on `-EILSEQ` in the block layer).
#[must_use]
pub const fn is_crc_class(e: &Error) -> bool {
    matches!(
        e,
        Error::Device(
            Fault::Command(CmdError::Crc | CmdError::EndBit | CmdError::Index)
                | Fault::Data(DataError::Crc | DataError::EndBit | DataError::Tuning)
        )
    )
}

impl core::fmt::Display for BadRegister {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            BadRegister::Csd => "CSD",
            BadRegister::Cid => "CID",
            BadRegister::Scr => "SCR",
            BadRegister::ExtCsd => "EXT_CSD",
        })
    }
}

impl core::fmt::Display for CardStatus {
    /// The error bits (`R1_STATUS`), as Linux prints them.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:#010x}", self.errors())
    }
}

/// Why a command failed (`cmd->error`; `sdhci_cmd_irq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CmdError {
    /// `SDHCI_INT_TIMEOUT`: no response (`-ETIMEDOUT`).
    Timeout,
    /// `SDHCI_INT_CRC`: response CRC error (`-EILSEQ`).
    Crc,
    /// `SDHCI_INT_END_BIT`: response end bit error (`-EILSEQ`).
    EndBit,
    /// `SDHCI_INT_INDEX`: response index mismatch (`-EILSEQ`).
    Index,
    /// `SDHCI_INT_AUTO_CMD_ERR` on the Auto CMD23 (`mrq->sbc->error`).
    AutoCmd23 {
        /// `SDHCI_AUTO_CMD_TIMEOUT` set: `-ETIMEDOUT`, else `-EILSEQ`.
        timeout: bool,
    },
    /// The controller never released its inhibit bits
    /// (`sdhci_send_command_retry`: "Controller never released inhibit
    /// bit(s)", `-EIO`).
    Inhibited,
    /// No interrupt arrived within the software timeout
    /// (`sdhci_timeout_timer`: "Timeout waiting for hardware cmd
    /// interrupt", `-ETIMEDOUT`).
    NoInterrupt,
}

/// Why a data transfer failed (`data->error`; `sdhci_data_irq`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DataError {
    /// `SDHCI_INT_DATA_TIMEOUT` (`-ETIMEDOUT`), also the Auto CMD12 timeout.
    Timeout,
    /// `SDHCI_INT_DATA_CRC` (`-EILSEQ`), also a data command's `CRC`
    /// without `TIMEOUT` and the Auto CMD12 CRC error.
    Crc,
    /// `SDHCI_INT_DATA_END_BIT` (`-EILSEQ`).
    EndBit,
    /// `SDHCI_INT_ADMA_ERROR` (`-EIO`), with `SDHCI_ADMA_ERROR`.
    Adma {
        /// The ADMA Error Status register.
        status: u8,
    },
    /// `SDHCI_INT_TUNING_ERROR` (`-EILSEQ`; `TUNED_CLK` was cleared).
    Tuning,
    /// No interrupt arrived within the data timeout
    /// (`sdhci_timeout_data_timer`: "Timeout waiting for hardware
    /// interrupt", `-ETIMEDOUT`).
    NoInterrupt,
    /// The CMD12 after an open-ended transfer failed.
    Stop(CmdError),
}

/// Which card register could not be decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BadRegister {
    /// `mmc_decode_csd`: "unrecognised CSD structure version".
    Csd,
    /// `mmc_decode_cid`: "card has unknown MMCA version".
    Cid,
    /// `mmc_decode_scr`: "unrecognised SCR structure version" or "invalid bus width".
    Scr,
    /// `mmc_decode_ext_csd`: "unrecognised EXT_CSD structure version", or
    /// a high-capacity card without a readable EXT_CSD.
    ExtCsd,
}

/// What a timed-out wait was for.
impl core::fmt::Display for CmdError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            CmdError::Timeout => f.write_str("no response (command timeout)"),
            CmdError::Crc => f.write_str("response CRC error"),
            CmdError::EndBit => f.write_str("response end bit error"),
            CmdError::Index => f.write_str("response index error"),
            CmdError::AutoCmd23 { timeout } => {
                write!(
                    f,
                    "Auto CMD23 {}",
                    if *timeout { "timeout" } else { "CRC error" }
                )
            }
            CmdError::Inhibited => f.write_str("controller never released inhibit bits"),
            CmdError::NoInterrupt => {
                f.write_str("no command interrupt within the software timeout")
            }
        }
    }
}

impl core::fmt::Display for DataError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            DataError::Timeout => f.write_str("data timeout"),
            DataError::Crc => f.write_str("data CRC error"),
            DataError::EndBit => f.write_str("data end bit error"),
            DataError::Adma { status } => write!(f, "ADMA error (status {status:#04x})"),
            DataError::Tuning => f.write_str("tuning error"),
            DataError::NoInterrupt => f.write_str("no data interrupt within the software timeout"),
            DataError::Stop(e) => write!(f, "stop command failed: {e}"),
        }
    }
}

/// A [`hw::wait::until`] whose probe can itself fail (a register read all
/// ones, the card leaving): one `Result`.
pub(crate) fn flatten<T>(r: core::result::Result<Result<T>, hw::wait::Waited<Wait>>) -> Result<T> {
    r.map_err(Error::from).and_then(|r| r)
}
