//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux returns `-EBUSY`/`-EINVAL` from `check_hw_ready()`,
//! `read_poll_timeout()` and its loops and logs a line; here a timed-out
//! wait is [`Error::Timeout`] with its [`Wait`] label, and an all-ones
//! register read is [`Error::Gone`]. What the device or its firmware
//! reports (a checksum failure, a firmware that never comes ready, an H2C
//! queue that does not add up) is a [`Fault`].

use hw::RingError;

use crate::wire::efuse::EfuseError;
use crate::wire::fw::FwError;

hw::errors! {
    /// What a timed-out wait was for. Each names the Linux poll it
    /// corresponds to.
    pub enum Wait {
        /// `rtw_pwr_cmd_polling()` on the byte register at this offset.
        PowerPoll(u16) => "power sequence poll of {:#06x}",
        /// The power-off between two power-on attempts (`rtw_mac_power_on()`),
        /// whose result Linux ignores.
        PowerOff => "the power-off before another power-on",
        /// `rtw_dump_physical_efuse_map()`: `EF_FLAG` for one byte.
        Efuse => "EF_FLAG (an e-fuse byte)",
        /// `ltecoex_read_reg()` / `ltecoex_reg_write()`: `LTECOEX_READY`.
        LteCoex => "LTECOEX_READY",
        /// `rtw_fw_write_data_rsvd_page()`: `BCN_VALID` (the reserved page landed).
        BcnValid => "BCN_VALID (the reserved page to land)",
        /// `iddma_enable()`: `DDMACH0_OWN` to clear.
        Ddma => "DDMACH0_OWN to clear",
        /// `download_firmware_validate()`: `MCUFW_CTRL` to read `FW_READY`.
        FwReady => "MCUFW_CTRL to read FW_READY",
        /// `en_download_firmware_legacy()`: `MCUFWDL_EN` to stick.
        FwdlEnable => "MCUFWDL_EN to stick",
        /// `download_firmware_legacy()`: `FWDL_CHK_RPT`.
        FwdlReport => "FWDL_CHK_RPT",
        /// `download_firmware_validate_legacy()`: `FW_READY_LEGACY`.
        FwReadyLegacy => "MCUFW_CTRL to read FW_READY_LEGACY",
        /// `__priority_queue_cfg()`: `AUTO_INIT_LLT` to clear.
        Llt => "AUTO_INIT_LLT to clear",
        /// `rtw_fw_send_h2c_command()`: the mailbox's `HMETFR` bit to clear.
        H2cBox(u8) => "H2C mailbox {} to empty",
        /// Room on the H2C queue (`avail_desc()`); Linux fails at once.
        H2cRoom => "room on the H2C queue",
        /// A C2H event with this id answering an H2C.
        C2h(u8) => "C2H {:#04x}",
        /// `rtw_dbi_write8()` / `rtw_dbi_read8()`: the DBI flag to clear.
        Dbi => "the DBI flag to clear",
        /// `rtw_mdio_write()`: `MDIO_WFLAG_V1` to clear.
        Mdio => "MDIO_WFLAG_V1 to clear",
        /// `rtw_power_mode_change()`: the firmware's CPWM toggle.
        Cpwm => "the CPWM toggle (power-mode acknowledgement)",
        /// `__pci_flush_queue()`: the device index to reach the host's.
        TxFlush(u8) => "TX queue {} to drain",
        /// `__rtw_mac_flush_prio_queue()`: reserved pages all available.
        PrioFlush(u8) => "priority queue {} to drain",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A ring length outside `2..=` the 12-bit index field.
        RingSize(u32) => "a ring of {} descriptors",
        /// A ring or buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// A ring buffer not aligned as the device needs.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// A buffer the 32-bit descriptors cannot address.
        BufferAddress => "buffer above 4 GiB (rtw88 descriptors are 32-bit)",
        /// The firmware file failed to parse.
        Firmware(FwError) => "firmware: {}",
        /// A frame longer than its descriptor can describe.
        FrameTooLong(u32) => "frame of {} bytes too long for one descriptor",
        /// An H2C longer than the command or packet it travels in.
        H2cTooLong(usize) => "H2C of {} bytes too long",
        /// No free descriptor: reclaim and retry.
        RingFull => "no free descriptor",
        /// A queue the operation does not apply to.
        Queue(u8) => "TX queue {} not usable for this",
        /// An operation called in the wrong lifecycle state.
        State => "not valid in the current state",
    }

    /// What this driver or chip does not do.
    pub enum Unsupported {
        /// The PCI id is not in any rtw88 `*_id_table`.
        Device(hw::PciId) => "PCI device {} not in the rtw88 id tables",
        /// An operation the chip's CPU family does not have.
        Sequence { chip: &'static str, what: &'static str } => "{what} on {chip}",
    }

    /// What the device or its firmware reported.
    pub enum Fault {
        /// `check_fw_checksum()`: `DDMACH0_CHKSUM_STS` after the part at this address.
        FwChecksum(u32) => "firmware checksum failed at {:#x}",
        /// `download_firmware_validate()`: the firmware key is `ILLEGAL_KEY_GROUP`.
        FwKey => "invalid firmware key",
        /// `rtw_set_trx_fifo_info()`: the reserved pages do not fit or do not line up.
        FifoLayout => "TX FIFO reserved-page layout does not fit",
        /// `init_h2c()`: the H2C queue's free space is not its size after init.
        H2cQueue { free: u32, size: u32 } => "H2C queue has {free} free of {size}",
        /// `rtw_dump_hw_feature()`: `REG_C2HEVT` does not hold a feature report.
        HwFeature(u8) => "C2HEVT holds {:#04x}, not a hardware feature report",
        /// The e-fuse map failed to decode (`rtw_dump_logical_efuse_map()`).
        Efuse(EfuseError) => "e-fuse: {}",
        /// A device index beyond the ring (a corrupt or hostile device).
        BadIndex { ring: u8, idx: u16 } => "ring {ring} reported index {idx}",
        /// An RX descriptor Linux would drop (`rtw_rx_query_rx_desc()` returning `-EINVAL`).
        RxDesc => "malformed RX descriptor",
        /// The firmware crashed (`REG_MCU_TST_CFG == VAL_FW_TRIGGER`).
        FwCrash => "firmware crashed",
    }
}

impl From<FwError> for Error {
    #[inline]
    fn from(e: FwError) -> Self {
        Invalid::Firmware(e).into()
    }
}

impl From<EfuseError> for Error {
    #[inline]
    fn from(e: EfuseError) -> Self {
        Fault::Efuse(e).into()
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn messages() {
        let e: Error = Fault::FwChecksum(0x20_0000).into();
        assert_eq!(e.to_string(), "firmware checksum failed at 0x200000");
        assert_eq!(e.kind(), hw::error::Kind::Device);
        assert_eq!(Wait::H2cBox(2).to_string(), "H2C mailbox 2 to empty");
        let e: Error = FwError::Truncated.into();
        assert_eq!(e.kind(), hw::error::Kind::Invalid);
    }
}
