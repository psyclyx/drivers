//! Everything that can go wrong, as data.
//!
//! The driver never panics on device or card behaviour. Linux's SDHCI and
//! MMC core report `-ETIMEDOUT`, `-EILSEQ`, `-EIO`, `-ENOMEDIUM`,
//! `-EBADMSG`, `-EINVAL`, `-EOPNOTSUPP`; here each has a variant that
//! says what was being done, so the caller can retry, re-tune, re-init or
//! give up as Linux's block layer would.

use pure_hw::{Timeout, WaitError};

use crate::wire::CardStatus;

/// A control-path or request failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait on the controller or the card elapsed.
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register read as all ones: the controller is no longer answering
    /// on the bus (`sdhci_irq`: `intmask == 0xffffffff`,
    /// `sdhci_pci_remove_slot`: `scratch == (u32)-1` is "dead").
    ControllerGone,
    /// No card in the slot (`sdhci_present_error`: `-ENOMEDIUM`), or the
    /// card left during the request (`sdhci_card_event`: "Card removed
    /// during transfer!").
    NoCard,
    /// The command failed (`cmd->error`).
    Command(CmdError),
    /// The data transfer failed (`data->error`).
    Data(DataError),
    /// The card answered with error bits in R1 (`R1_STATUS(status)`;
    /// `mmc_switch_status_error`'s `-EBADMSG` on `R1_SWITCH_ERROR`).
    CardStatus(CardStatus),
    /// The card stayed busy past Linux's bound (`__mmc_poll_for_busy`:
    /// "Card stuck being busy!", `-ETIMEDOUT`).
    CardBusy,
    /// CMD8's echoed pattern did not match (`__mmc_send_if_cond`: `-EIO`).
    IfCondMismatch,
    /// The card and host share no voltage (`mmc_select_voltage`: "no
    /// support for card's volts", `-EINVAL`).
    NoCommonVoltage,
    /// The card's CSD, CID, SCR or EXT_CSD is not one the decoders know.
    BadRegister(BadRegister),
    /// The 1.8 V signal voltage switch failed and the card was power
    /// cycled (`mmc_set_uhs_voltage`: `-EAGAIN`); the caller retries
    /// without UHS as `mmc_sd_get_cid` does.
    VoltageSwitchFailed,
    /// Tuning failed after every attempt (`__sdhci_execute_tuning`:
    /// "Tuning failed, falling back to fixed sampling clock").
    TuningFailed,
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// The device, card or request is outside what this driver implements.
    Unsupported(Unsupported),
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
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// A `SOFTWARE_RESET` bit to clear (`sdhci_reset`: "Reset 0x%x never
    /// completed", 100 ms).
    ResetClear {
        /// The `SDHCI_RESET_*` mask written.
        mask: u8,
    },
    /// `CLOCK_CONTROL.INT_STABLE` after enabling the internal clock
    /// (`sdhci_enable_clk`: "Internal clock never stabilised", 150 ms).
    InternalClockStable,
    /// `INT_STABLE` after enabling the PLL in v4 mode ("PLL clock never
    /// stabilised", 150 ms).
    PllStable,
    /// `PRESENT_STATE` inhibit bits to clear (`sdhci_send_command_retry`,
    /// ~10 ms).
    Inhibit,
    /// The command-complete or error interrupt (`sdhci_timeout_timer`).
    CommandComplete,
    /// The transfer-complete or error interrupt (`sdhci_timeout_data_timer`).
    TransferComplete,
    /// Buffer Read Ready after a tuning command (`sdhci_send_tuning`, 50 ms).
    TuningBufferReady,
    /// `CMD13` to report the card ready (`__mmc_poll_for_busy`).
    CardReady,
    /// The card's power-up bit in ACMD41 / CMD1 (`mmc_send_app_op_cond`
    /// 2 s, `mmc_send_op_cond` 1 s).
    OpCond,
    /// `HOST_CONTROL2.VDD_180` to follow a signal voltage switch
    /// (`sdhci_start_signal_voltage_switch`, 5 ms).
    SignalVoltage,
    /// `PRESENT_STATE.CD_STABLE` after a reset (`amd_sdhci_reset`).
    CardDetectStable,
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
    /// A segment address is not 4-byte aligned (`SDHCI_ADMA2_ALIGN`,
    /// `SDHCI_QUIRK_32BIT_DMA_ADDR`); Linux bounces, this driver cannot.
    SegmentMisaligned,
    /// A segment length is not a multiple of 4 and the controller needs
    /// that (`SDHCI_QUIRK_32BIT_ADMA_SIZE` / `32BIT_DMA_SIZE`).
    SegmentLength,
    /// No bytes to transfer.
    NoSegments,
    /// More segments than `SDHCI_MAX_SEGS`, or more than one for SDMA.
    TooManySegments {
        /// Segments supplied.
        count: usize,
        /// Segments allowed.
        max: usize,
    },
    /// The segments do not add up to `blksz * blocks`.
    SegmentsMismatch {
        /// Bytes the blocks need.
        need: u64,
        /// Bytes the segments supply.
        have: u64,
    },
    /// Block size zero, above the controller's maximum, or block count
    /// zero / above 65535 / above 1 with `SDHCI_QUIRK_NO_MULTIBLOCK`
    /// (`sdhci_initialize_data`'s `BUG_ON`s and `mmc->max_blk_*`).
    BlockGeometry {
        /// Block size requested.
        blksz: u16,
        /// Block count requested.
        blocks: u16,
    },
    /// A request while another is in flight.
    Busy,
    /// No request is in flight.
    Idle,
    /// A clock request of zero where the card needs one, or a frequency
    /// the host cannot divide down to.
    Clock(u32),
    /// A bus width the host or card cannot do.
    BusWidth,
    /// A block address beyond the card's capacity.
    Address,
    /// The erase range is empty or not aligned as the spec requires.
    EraseRange,
}

/// What this driver does not implement or the device does not offer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Unsupported {
    /// The controller version is above 4.20 ("Unknown controller
    /// version"), or below 1.00's layout.
    Version(u8),
    /// The PCI function's programming interface is vendor specific
    /// ("Vendor specific interface. Aborting.") or unknown.
    VendorInterface(u8),
    /// The capabilities give no base clock and the caller supplied none
    /// ("Hardware doesn't specify base clock frequency").
    NoBaseClock,
    /// The capabilities give no timeout clock and the caller supplied
    /// none ("Hardware doesn't specify timeout clock frequency").
    NoTimeoutClock,
    /// The capabilities report no supply voltage ("Hardware doesn't report
    /// any support voltages").
    NoVoltages,
    /// DMA was requested but the controller has none the driver can use.
    NoDma,
    /// The card did not answer ACMD41 or CMD1: not an SD card / not an
    /// eMMC device (SDIO is not implemented).
    NotThisCardType,
    /// The card is write protected (`mmc_card_set_readonly`) and a write
    /// was requested.
    ReadOnly,
    /// The card has no erase command class or erase size.
    NoErase,
    /// A signal voltage the host cannot drive (`SDHCI_SIGNALING_*`).
    SignalVoltage,
    /// SDIO.
    Sdio,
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

impl From<CmdError> for Error {
    fn from(e: CmdError) -> Self {
        Error::Command(e)
    }
}

impl From<DataError> for Error {
    fn from(e: DataError) -> Self {
        Error::Data(e)
    }
}

impl Error {
    /// Map a `wait_bit`/`wait_field` failure: all ones is the controller
    /// gone, a timeout names what was polled.
    #[inline]
    #[must_use]
    pub const fn from_wait(what: Wait, e: WaitError) -> Self {
        match e {
            WaitError::Gone => Error::ControllerGone,
            WaitError::Timeout(t) => Error::Timeout {
                waiting_for: what,
                timeout: t,
            },
        }
    }
    /// A timeout error for `what`.
    #[inline]
    #[must_use]
    pub const fn timed_out(what: Wait, timeout: Timeout) -> Self {
        Error::Timeout {
            waiting_for: what,
            timeout,
        }
    }
    /// Linux's `-EILSEQ`: a CRC-class error that a re-tune may fix
    /// (`mmc_retune_needed` on `-EILSEQ` in the block layer).
    #[must_use]
    pub const fn is_crc_class(&self) -> bool {
        matches!(
            self,
            Error::Command(CmdError::Crc | CmdError::EndBit | CmdError::Index)
                | Error::Data(DataError::Crc | DataError::EndBit | DataError::Tuning)
        )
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
            Error::NoCard => f.write_str("no card present"),
            Error::Command(e) => write!(f, "command error: {e}"),
            Error::Data(e) => write!(f, "data error: {e}"),
            Error::CardStatus(s) => write!(f, "card status error bits {:#010x}", s.errors()),
            Error::CardBusy => f.write_str("card stuck being busy"),
            Error::IfCondMismatch => f.write_str("CMD8 check pattern mismatch"),
            Error::NoCommonVoltage => f.write_str("no support for card's voltages"),
            Error::BadRegister(r) => write!(f, "unrecognised {r:?} contents"),
            Error::VoltageSwitchFailed => f.write_str("signal voltage switch failed"),
            Error::TuningFailed => f.write_str("tuning failed"),
            Error::Invalid(i) => write!(f, "invalid argument: {i}"),
            Error::Unsupported(u) => write!(f, "unsupported: {u}"),
        }
    }
}

impl core::error::Error for Error {}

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

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Wait::ResetClear { mask } => write!(f, "SOFTWARE_RESET {mask:#04x} to clear"),
            Wait::InternalClockStable => f.write_str("CLOCK_CONTROL.INT_STABLE"),
            Wait::PllStable => f.write_str("CLOCK_CONTROL.INT_STABLE after PLL enable"),
            Wait::Inhibit => f.write_str("PRESENT_STATE inhibit bits to clear"),
            Wait::CommandComplete => f.write_str("command complete interrupt"),
            Wait::TransferComplete => f.write_str("transfer complete interrupt"),
            Wait::TuningBufferReady => f.write_str("Buffer Read Ready after the tuning command"),
            Wait::CardReady => f.write_str("the card to leave the programming state"),
            Wait::OpCond => f.write_str("the card's power-up bit (ACMD41/CMD1)"),
            Wait::SignalVoltage => f.write_str("HOST_CONTROL2.VDD_180 to settle"),
            Wait::CardDetectStable => f.write_str("PRESENT_STATE.CD_STABLE"),
        }
    }
}

impl core::fmt::Display for Invalid {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Invalid::BufferTooSmall { need, have } => {
                write!(f, "buffer too small: need {need} bytes, have {have}")
            }
            Invalid::BufferMisaligned { align } => write!(f, "buffer not {align}-byte aligned"),
            Invalid::SegmentMisaligned => f.write_str("segment address not 4-byte aligned"),
            Invalid::SegmentLength => f.write_str("segment length not a multiple of 4"),
            Invalid::NoSegments => f.write_str("no data segments"),
            Invalid::TooManySegments { count, max } => {
                write!(f, "{count} segments, at most {max} allowed")
            }
            Invalid::SegmentsMismatch { need, have } => {
                write!(f, "segments supply {have} bytes, blocks need {need}")
            }
            Invalid::BlockGeometry { blksz, blocks } => {
                write!(f, "bad block geometry: {blocks} x {blksz} bytes")
            }
            Invalid::Busy => f.write_str("a request is already in flight"),
            Invalid::Idle => f.write_str("no request in flight"),
            Invalid::Clock(hz) => write!(f, "clock {hz} Hz not programmable"),
            Invalid::BusWidth => f.write_str("bus width not available"),
            Invalid::Address => f.write_str("block address beyond capacity"),
            Invalid::EraseRange => f.write_str("bad erase range"),
        }
    }
}

impl core::fmt::Display for Unsupported {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Unsupported::Version(v) => write!(f, "unknown controller version {v}"),
            Unsupported::VendorInterface(i) => write!(f, "PCI programming interface {i:#x}"),
            Unsupported::NoBaseClock => {
                f.write_str("hardware doesn't specify base clock frequency")
            }
            Unsupported::NoTimeoutClock => {
                f.write_str("hardware doesn't specify timeout clock frequency")
            }
            Unsupported::NoVoltages => f.write_str("hardware doesn't report any support voltages"),
            Unsupported::NoDma => f.write_str("no usable DMA engine"),
            Unsupported::NotThisCardType => f.write_str("card does not answer this init sequence"),
            Unsupported::ReadOnly => f.write_str("card is write protected"),
            Unsupported::NoErase => f.write_str("card cannot erase"),
            Unsupported::SignalVoltage => f.write_str("host cannot drive that signal voltage"),
            Unsupported::Sdio => f.write_str("SDIO is not implemented"),
        }
    }
}

/// `Result` with this crate's error.
pub type Result<T> = core::result::Result<T, Error>;
