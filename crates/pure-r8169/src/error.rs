//! Everything that can go wrong, as data.
//!
//! Linux `r8169_main.c` logs a failed `rtl_loop_wait()` ("%s == %d (loop:
//! %d, delay: %lu)") and carries on, and `rtl_task()` resets the chip on a
//! Tx timeout or a PCI error. Here every failure is a value the caller sees,
//! so it can decide between retrying, resetting and giving up. Where Linux
//! continues after a timed-out wait this crate returns the
//! [`Error::Timeout`] and stops the sequence; the README records the
//! difference.

use pure_hw::{RingError, Timeout, WaitError};

/// A control-path failure.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Error {
    /// A bounded wait elapsed (`rtl_loop_wait()` ran out of iterations).
    Timeout {
        /// What the driver was waiting for.
        waiting_for: Wait,
        /// The bound that was missed.
        timeout: Timeout,
    },
    /// A register reads all ones: the device is no longer on the bus
    /// (`rtl_init_one()`: "PCI read failed"; `rtl8169_interrupt()`:
    /// `(status & 0xffff) == 0xffff`; `rtl_task()`: `RTL_R32(TxConfig) == ~0`).
    ControllerGone,
    /// The `TxConfig` chip id matched no row of `rtl_chip_infos`
    /// (`rtl_init_one()`: "unknown chip XID %x").
    UnknownChip {
        /// The id (`(TxConfig >> 20) & 0xfcf`, or `TX_CONFIG_V2` when
        /// `extended`).
        xid: u32,
        /// Whether `xid` is the extended id.
        extended: bool,
    },
    /// The device raised `SYSErr` (`rtl8169_pcierr_interrupt()`): a PCI
    /// error on 8169 parts. The caller reads and clears `PCI_STATUS` and
    /// resets the chip (`RTL_FLAG_TASK_RESET_PENDING`).
    PciError,
    /// A firmware blob failed `rtl_fw_format_ok()`/`rtl_fw_data_ok()`.
    Firmware(FwError),
    /// The PHY register `0x06` on page 5 did not read the value a firmware
    /// load expects (`rtl8168d_apply_firmware_cond()`: "chipset not ready
    /// for firmware"). The firmware was not written.
    PhyNotReadyForFirmware {
        /// What was read.
        got: u16,
        /// What was expected.
        want: u16,
    },
    /// The caller passed something the driver cannot use.
    Invalid(Invalid),
    /// This chip version or feature is not implemented here (an honest gap,
    /// see the README).
    Unsupported(&'static str),
}

/// What a timed-out wait was for. Each variant names the Linux
/// `DECLARE_RTL_COND` it corresponds to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Wait {
    /// `rtl_eriar_cond`: `ERIAR.FLAG` (set after a read, clear after a write).
    EriarFlag,
    /// `rtl_ocp_gphy_cond`: `GPHY_OCP.FLAG`.
    GphyOcpFlag,
    /// `rtl_phyar_cond`: `PHYAR.FLAG`.
    PhyarFlag,
    /// `rtl_ephyar_cond`: `EPHYAR.FLAG`.
    EphyarFlag,
    /// `rtl_ocpar_cond`: `OCPAR.FLAG` (8168dp).
    OcparFlag,
    /// `rtl_csiar_cond`: `CSIAR.FLAG`.
    CsiarFlag,
    /// `rtl_efusear_cond`: `EFUSEAR.FLAG`.
    EfusearFlag,
    /// `rtl_counters_cond`: `CounterAddrLow.{CounterReset,CounterDump}` to clear.
    CountersCmd,
    /// `rtl_chipcmd_cond`: `ChipCmd.CmdReset` to clear (`rtl_hw_reset()`).
    ChipReset,
    /// `rtl_npq_cond`: `TxPoll.NPQ` to clear (8168dp quiesce).
    Npq,
    /// `rtl_txcfg_empty_cond`: `TxConfig.TXCFG_EMPTY`.
    TxcfgEmpty,
    /// `rtl_rxtx_empty_cond`: `MCU.RXTX_EMPTY`.
    RxtxEmpty,
    /// `rtl_rxtx_empty_cond_2`: `IntrMitigate & 0x0103 == 0x0103` (8125b+).
    RxtxEmpty2,
    /// `rtl_link_list_ready_cond`: `MCU.LINK_LIST_RDY`.
    LinkListReady,
    /// `rtl_dp_ocp_read_cond`: bit 11 of the 8168dp OCP status register.
    DashDpOcp,
    /// `rtl_ep_ocp_read_cond`: bit 0 of 8168ep OOB register `0x124`.
    DashEpOcp,
    /// `rtl_ocp_tx_cond`: `IBISR0 & 0x20` (`rtl8168ep_stop_cmac()`).
    OcpTx,
    /// `rtl_mac_ocp_e00e_cond`: MAC OCP `0xe00e` bit 13 to clear (8125).
    MacOcpE00e,
    /// `r8127_sds_cmd_cond`: `R8127_SDS_CMD.EXEC` to clear.
    SdsCmd,
    /// `BMCR.RESET` to clear after a firmware load (`r8169_apply_firmware()`).
    PhyReset,
}

/// Why a firmware blob was rejected (`rtl_fw_format_ok()`, `rtl_fw_data_ok()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FwError {
    /// Shorter than one opcode (`fw->size < FW_OPCODE_SIZE`).
    TooShort,
    /// New-format header does not fit (`fw->size < sizeof(*fw_info)`).
    HeaderTruncated,
    /// The byte sum over the whole file is not zero.
    Checksum,
    /// `fw_start > fw->size`.
    StartOutOfRange,
    /// `fw_len > (fw->size - start) / FW_OPCODE_SIZE`.
    LengthOutOfRange,
    /// Old format with a size that is not a multiple of four.
    Unaligned,
    /// An action with an opcode `rtl_fw_data_ok()` does not know
    /// ("Invalid action 0x%08x").
    InvalidAction {
        /// Index of the action.
        index: usize,
        /// The raw action word.
        action: u32,
    },
    /// A jump or skip target outside the program ("Out of range of firmware").
    OutOfRange {
        /// Index of the action.
        index: usize,
    },
}

/// Arguments the driver rejected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Invalid {
    /// A descriptor ring must hold between 2 and `NUM_TX_DESC`/`NUM_RX_DESC`
    /// (256) descriptors.
    RingSize(u32),
    /// A ring buffer is too small for its descriptor count.
    BufferTooSmall {
        /// Bytes required.
        need: usize,
        /// Bytes supplied.
        have: usize,
    },
    /// Rings must be 256-byte aligned ("Rx and Tx descriptors needs 256
    /// bytes alignment", `rtl_open()`).
    BufferMisaligned {
        /// Required alignment in bytes.
        align: u64,
    },
    /// The PCI id is not in `rtl8169_pci_tbl`.
    UnknownDevice(pure_hw::PciId),
    /// A frame segment longer than a descriptor can describe (16 bits).
    SegmentTooLong(u32),
    /// A transmit with no bytes.
    EmptyFrame,
    /// A TSO MSS above `TD_MSS_MAX` (0x7ff).
    Mss(u16),
    /// A transport header offset the descriptor cannot encode
    /// (`GTTCPHO_MAX`/`TCPHO_MAX`).
    TransportOffset(u16),
    /// An ERI address that is not dword aligned, or an empty byte mask
    /// (`_rtl_eri_write()` `WARN`).
    EriAddress(u16),
    /// An OCP register that is odd or above `0xffff`
    /// (`rtl_ocp_reg_failure()`).
    OcpRegister(u32),
    /// A CSI address that is not dword aligned (`rtl_csi_mod()` `WARN`).
    CsiAddress(u16),
    /// A coalescing request outside the hardware's range
    /// (`rtl_set_coalesce()`: `-ERANGE`/`-EINVAL`).
    Coalesce,
    /// The feature is not available on this chip (`-EOPNOTSUPP`).
    NotOnThisChip,
    /// Wake-on-LAN options outside `WAKE_ANY`.
    WolOptions(u32),
}

impl From<Invalid> for Error {
    fn from(e: Invalid) -> Self {
        Error::Invalid(e)
    }
}

impl From<FwError> for Error {
    fn from(e: FwError) -> Self {
        Error::Firmware(e)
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
}

impl core::fmt::Display for Wait {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str(match self {
            Wait::EriarFlag => "rtl_eriar_cond (ERIAR.FLAG)",
            Wait::GphyOcpFlag => "rtl_ocp_gphy_cond (GPHY_OCP.FLAG)",
            Wait::PhyarFlag => "rtl_phyar_cond (PHYAR.FLAG)",
            Wait::EphyarFlag => "rtl_ephyar_cond (EPHYAR.FLAG)",
            Wait::OcparFlag => "rtl_ocpar_cond (OCPAR.FLAG)",
            Wait::CsiarFlag => "rtl_csiar_cond (CSIAR.FLAG)",
            Wait::EfusearFlag => "rtl_efusear_cond (EFUSEAR.FLAG)",
            Wait::CountersCmd => "rtl_counters_cond (CounterAddrLow command bits)",
            Wait::ChipReset => "rtl_chipcmd_cond (ChipCmd.CmdReset)",
            Wait::Npq => "rtl_npq_cond (TxPoll.NPQ)",
            Wait::TxcfgEmpty => "rtl_txcfg_empty_cond (TxConfig.TXCFG_EMPTY)",
            Wait::RxtxEmpty => "rtl_rxtx_empty_cond (MCU.RXTX_EMPTY)",
            Wait::RxtxEmpty2 => "rtl_rxtx_empty_cond_2 (IntrMitigate 0x0103)",
            Wait::LinkListReady => "rtl_link_list_ready_cond (MCU.LINK_LIST_RDY)",
            Wait::DashDpOcp => "rtl_dp_ocp_read_cond (8168dp OCP bit 11)",
            Wait::DashEpOcp => "rtl_ep_ocp_read_cond (8168ep OOB 0x124 bit 0)",
            Wait::OcpTx => "rtl_ocp_tx_cond (IBISR0 bit 5)",
            Wait::MacOcpE00e => "rtl_mac_ocp_e00e_cond (MAC OCP 0xe00e bit 13)",
            Wait::SdsCmd => "r8127_sds_cmd_cond (R8127_SDS_CMD.EXEC)",
            Wait::PhyReset => "BMCR.RESET to clear after firmware",
        })
    }
}

impl core::fmt::Display for FwError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            FwError::TooShort => f.write_str("firmware shorter than one opcode"),
            FwError::HeaderTruncated => f.write_str("firmware header truncated"),
            FwError::Checksum => f.write_str("firmware checksum invalid"),
            FwError::StartOutOfRange => f.write_str("firmware start beyond file"),
            FwError::LengthOutOfRange => f.write_str("firmware length beyond file"),
            FwError::Unaligned => f.write_str("firmware size not a multiple of 4"),
            FwError::InvalidAction { index, action } => {
                write!(f, "invalid action {action:#010x} at index {index}")
            }
            FwError::OutOfRange { index } => {
                write!(f, "out of range of firmware at index {index}")
            }
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            Error::Timeout {
                waiting_for,
                timeout,
            } => write!(f, "{timeout} waiting for {waiting_for}"),
            Error::ControllerGone => f.write_str("device not responding (register reads all ones)"),
            Error::UnknownChip { xid, extended } => write!(
                f,
                "unknown chip {}XID {xid:x}, contact r8169 maintainers",
                if *extended { "ext" } else { "" }
            ),
            Error::PciError => f.write_str("PCI error (SYSErr)"),
            Error::Firmware(e) => write!(f, "unable to load firmware: {e}"),
            Error::PhyNotReadyForFirmware { got, want } => {
                write!(
                    f,
                    "chipset not ready for firmware ({got:#06x} != {want:#06x})"
                )
            }
            Error::Invalid(i) => write!(f, "invalid argument: {i:?}"),
            Error::Unsupported(what) => write!(f, "not implemented: {what}"),
        }
    }
}

impl core::error::Error for Error {}
impl core::error::Error for FwError {}
