//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux `r8169_main.c` logs a failed `rtl_loop_wait()` ("%s == %d (loop:
//! %d, delay: %lu)") and carries on, and `rtl_task()` resets the chip on a
//! Tx timeout or a PCI error. Here every failure is a value the caller sees,
//! so it can decide between retrying, resetting and giving up. Where Linux
//! continues after a timed-out wait this crate returns the
//! [`Error::Timeout`] and stops the sequence; the README records the
//! difference. A register reading all ones (`rtl_init_one()`: "PCI read
//! failed"; `rtl8169_interrupt()`: `(status & 0xffff) == 0xffff`;
//! `rtl_task()`: `RTL_R32(TxConfig) == ~0`) is [`Error::Gone`].

use hw::RingError;

hw::errors! {
    /// What a timed-out wait was for. Each variant names the Linux
    /// `DECLARE_RTL_COND` it corresponds to.
    pub enum Wait {
        /// `rtl_eriar_cond`: `ERIAR.FLAG` (set after a read, clear after a write).
        EriarFlag => "rtl_eriar_cond (ERIAR.FLAG)",
        /// `rtl_ocp_gphy_cond`: `GPHY_OCP.FLAG`.
        GphyOcpFlag => "rtl_ocp_gphy_cond (GPHY_OCP.FLAG)",
        /// `rtl_phyar_cond`: `PHYAR.FLAG`.
        PhyarFlag => "rtl_phyar_cond (PHYAR.FLAG)",
        /// `rtl_ephyar_cond`: `EPHYAR.FLAG`.
        EphyarFlag => "rtl_ephyar_cond (EPHYAR.FLAG)",
        /// `rtl_ocpar_cond`: `OCPAR.FLAG` (8168dp).
        OcparFlag => "rtl_ocpar_cond (OCPAR.FLAG)",
        /// `rtl_csiar_cond`: `CSIAR.FLAG`.
        CsiarFlag => "rtl_csiar_cond (CSIAR.FLAG)",
        /// `rtl_efusear_cond`: `EFUSEAR.FLAG`.
        EfusearFlag => "rtl_efusear_cond (EFUSEAR.FLAG)",
        /// `rtl_counters_cond`: `CounterAddrLow.{CounterReset,CounterDump}` to clear.
        CountersCmd => "rtl_counters_cond (CounterAddrLow command bits)",
        /// `rtl_chipcmd_cond`: `ChipCmd.CmdReset` to clear (`rtl_hw_reset()`).
        ChipReset => "rtl_chipcmd_cond (ChipCmd.CmdReset)",
        /// `rtl_npq_cond`: `TxPoll.NPQ` to clear (8168dp quiesce).
        Npq => "rtl_npq_cond (TxPoll.NPQ)",
        /// `rtl_txcfg_empty_cond`: `TxConfig.TXCFG_EMPTY`.
        TxcfgEmpty => "rtl_txcfg_empty_cond (TxConfig.TXCFG_EMPTY)",
        /// `rtl_rxtx_empty_cond`: `MCU.RXTX_EMPTY`.
        RxtxEmpty => "rtl_rxtx_empty_cond (MCU.RXTX_EMPTY)",
        /// `rtl_rxtx_empty_cond_2`: `IntrMitigate & 0x0103 == 0x0103` (8125b+).
        RxtxEmpty2 => "rtl_rxtx_empty_cond_2 (IntrMitigate 0x0103)",
        /// `rtl_link_list_ready_cond`: `MCU.LINK_LIST_RDY`.
        LinkListReady => "rtl_link_list_ready_cond (MCU.LINK_LIST_RDY)",
        /// `rtl_dp_ocp_read_cond`: bit 11 of the 8168dp OCP status register.
        DashDpOcp => "rtl_dp_ocp_read_cond (8168dp OCP bit 11)",
        /// `rtl_ep_ocp_read_cond`: bit 0 of 8168ep OOB register `0x124`.
        DashEpOcp => "rtl_ep_ocp_read_cond (8168ep OOB 0x124 bit 0)",
        /// `rtl_ocp_tx_cond`: `IBISR0 & 0x20` (`rtl8168ep_stop_cmac()`).
        OcpTx => "rtl_ocp_tx_cond (IBISR0 bit 5)",
        /// `rtl_mac_ocp_e00e_cond`: MAC OCP `0xe00e` bit 13 to clear (8125).
        MacOcpE00e => "rtl_mac_ocp_e00e_cond (MAC OCP 0xe00e bit 13)",
        /// `r8127_sds_cmd_cond`: `R8127_SDS_CMD.EXEC` to clear.
        SdsCmd => "r8127_sds_cmd_cond (R8127_SDS_CMD.EXEC)",
        /// `BMCR.RESET` to clear after a firmware load (`r8169_apply_firmware()`).
        PhyReset => "BMCR.RESET to clear after firmware",
        /// The chip quiesce of `rtl8169_cleanup()`: its failure is
        /// reported through `hw::ignore` and the reset goes ahead.
        Quiesce => "the engines to quiesce before reset",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A descriptor ring needs at least two descriptors.
        RingSize(u32) => "a ring of {} descriptors (at least 2)",
        /// A ring or table buffer is too small for its descriptor count.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// Rings must be 256-byte aligned ("Rx and Tx descriptors needs 256
        /// bytes alignment", `rtl_open()`).
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A frame segment longer than a descriptor can describe (16 bits).
        SegmentTooLong(u32) => "segment of {} bytes (a descriptor holds 16 bits)",
        /// IPv6 checksum or TSO offload on a chip with the v1 descriptor
        /// format (`rtl_chip_supports_csum_v2()` false): Linux never asks.
        Ipv6Offload => "IPv6 offload needs the v2 descriptor format",
        /// A transmit needs more descriptors than are free: reclaim and
        /// retry ([`TxError::RingFull`](crate::tx::TxError::RingFull)).
        RingFull { need: u32, free: u32 } => "transmit needs {need} descriptors, {free} free",
        /// A transmit with no bytes.
        EmptyFrame => "a transmit with no bytes",
        /// A TSO MSS above `TD_MSS_MAX` (0x7ff).
        Mss(u16) => "TSO MSS {} above 0x7ff",
        /// A transport header offset the descriptor cannot encode
        /// (`GTTCPHO_MAX`/`TCPHO_MAX`).
        TransportOffset(u16) => "transport header offset {} not encodable",
        /// An ERI address that is not dword aligned, or an empty byte mask
        /// (`_rtl_eri_write()` `WARN`).
        EriAddress(u16) => "ERI address {:#x}",
        /// An OCP register that is odd or above `0xffff`
        /// (`rtl_ocp_reg_failure()`).
        OcpRegister(u32) => "OCP register {:#x}",
        /// A CSI address that is not dword aligned (`rtl_csi_mod()` `WARN`).
        CsiAddress(u16) => "CSI address {:#x}",
        /// A coalescing request outside the hardware's range
        /// (`rtl_set_coalesce()`: `-ERANGE`/`-EINVAL`).
        Coalesce => "coalescing parameters out of range",
        /// An MTU outside `68..=jumbo_max` for this chip (`rtl_jumbo_max()`).
        Mtu(u32) => "MTU {} not supported by this chip",
        /// More interrupt vectors than the chip has (`get_max_irq_nvecs()`), or
        /// fewer than its minimum but more than one (`pci_alloc_irq_vectors()`
        /// gives `get_min_irq_nvecs()..=get_max_irq_nvecs()` or Linux falls
        /// back to one).
        IrqVectors(u32) => "{} interrupt vectors",
        /// No RSS queues wanted (`Config::rss_queues` is 0).
        RssQueues(u32) => "{} RSS queues",
        /// The Rx rings handed to `up`/`recover`/`hw_start` are not the
        /// controller's `rx_rings()`.
        RxRings { have: u32, need: u32 } => "{have} Rx rings handed in, {need} configured",
        /// Wake-on-LAN options outside `WAKE_ANY`.
        WolOptions(u32) => "Wake-on-LAN options {:#x}",
        /// A firmware blob failed `rtl_fw_format_ok()`/`rtl_fw_data_ok()`.
        Firmware(FwError) => "unable to load firmware: {}",
    }

    /// What this driver or chip does not do.
    pub enum Unsupported {
        /// The `TxConfig` chip id matched no row of `rtl_chip_infos`
        /// (`rtl_init_one()`: "unknown chip XID %x"). `extended` is set when
        /// `xid` is the `TX_CONFIG_V2` id.
        Chip { xid: u32, extended: bool } => "unknown chip XID {xid:#x} (extended: {extended})",
        /// The PCI id is not in `rtl8169_pci_tbl`.
        Device(hw::PciId) => "PCI device {} not in rtl8169_pci_tbl",
        /// `rtl8169_do_counters(CounterReset)` before `RTL_GIGA_MAC_VER_19`:
        /// those chips reset their tally counters only on a power cycle.
        CounterReset => "tally counter reset before RTL_GIGA_MAC_VER_19",
        /// A feature this chip version does not have (`-EOPNOTSUPP`).
        Feature => "not available on this chip version",
    }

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

impl From<FwError> for Error {
    #[inline]
    fn from(e: FwError) -> Self {
        Invalid::Firmware(e).into()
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

impl core::error::Error for FwError {}

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn messages() {
        let e: Error = Unsupported::Chip {
            xid: 0x7cf,
            extended: false,
        }
        .into();
        assert_eq!(
            e.to_string(),
            "unsupported: unknown chip XID 0x7cf (extended: false)"
        );
        let e: Error = FwError::Checksum.into();
        assert_eq!(
            e.to_string(),
            "invalid argument: unable to load firmware: firmware checksum invalid"
        );
        assert_eq!(e.kind(), hw::error::Kind::Invalid);
        assert_eq!(
            Wait::ChipReset.to_string(),
            "rtl_chipcmd_cond (ChipCmd.CmdReset)"
        );
    }
}
