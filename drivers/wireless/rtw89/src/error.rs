//! Everything that can go wrong, as data: the crate's `hw::errors!`
//! vocabulary.
//!
//! Linux returns `-EBUSY`/`-ETIMEDOUT` from `read_poll_timeout()` and logs
//! "\[ERR\]..." lines; here a timed-out wait is [`Error::Timeout`] with its
//! [`Wait`] label, and an all-ones register read is [`Error::Gone`]. What
//! the firmware reports (a download status, a done-ack return code, a SER
//! error) is a [`Fault`].

use hw::RingError;

use crate::wire::fw::FwError;

hw::errors! {
    /// What a timed-out wait was for. Each names the Linux poll it
    /// corresponds to.
    pub enum Wait {
        /// `pwr_cmd_poll()` / a `read_poll_timeout()` of a power-on
        /// function on the register at this offset.
        PowerPoll(u16) => "power sequence poll of {:#06x}",
        /// The power-off between two power-on attempts (`rtw89_mac_pwr_on()`),
        /// whose result Linux ignores.
        PowerOff => "the power-off before another power-on",
        /// `rtw89_mac_write_xtal_si_ax()`: `WL_XTAL_SI_CMD_POLL` to clear.
        XtalSi => "XTAL_SI_CMD_POLL to clear",
        /// `rtw89_pci_check_mdio()`: the MDIO read/write flag to clear.
        Mdio => "the MDIO flag to clear",
        /// `rtw89_pci_rst_bdram_ax()`: `RST_BDRAM` to clear.
        BdramReset => "RST_BDRAM to clear",
        /// `rtw89_pci_poll_txdma_ch_idle_ax()`.
        TxDmaIdle => "the TX DMA channels to idle",
        /// `rtw89_pci_poll_rxdma_ch_idle_ax()`.
        RxDmaIdle => "the RX DMA channels to idle",
        /// `rtw89_pci_poll_io_idle_ax()`.
        IoIdle => "PCIe IO to idle",
        /// `chk_dle_rdy_ax(true)`: `WDE_MGN_INI_RDY`.
        WdeReady => "WDE_MGN_INI_RDY",
        /// `chk_dle_rdy_ax(false)`: `PLE_MGN_INI_RDY`.
        PleReady => "PLE_MGN_INI_RDY",
        /// `rtw89_fwdl_check_path_ready_ax/_be(true)`: `H2C_PATH_RDY`.
        H2cPathReady => "H2C_PATH_RDY",
        /// `rtw89_fwdl_check_path_ready_ax/_be(false)`: `FWDL_PATH_RDY` (`DLFW_PATH_RDY`).
        FwdlPathReady => "FWDL_PATH_RDY",
        /// `rtw89_fw_check_rdy()`: `WCPU_FWDL_STS == WCPU_FW_INIT_RDY`.
        FwReady => "WCPU_FW_INIT_RDY",
        /// Room on the FWCMD ring (`rtw89_hci_check_and_reclaim_tx_resource(CH12)`).
        FwcmdRoom => "room on the FWCMD ring",
        /// A C2H done-ack for the H2C of this class and function.
        H2cDone { class: u8, func: u8 } => "the done-ack of H2C class {class:#x} func {func:#x}",
        /// `rtw89_fw_write_h2c_reg()`: `H2CREG_CTRL` to clear.
        H2cReg => "H2CREG_CTRL to clear",
        /// `rtw89_fw_read_c2h_reg()`: `C2HREG_CTRL` to set.
        C2hReg => "C2HREG_CTRL to set",
        /// `rtw89_mac_set_err_status()`: `HALT_H2C_CTRL` to clear.
        HaltH2c => "HALT_H2C_CTRL to clear",
        /// `rtw89_mac_get_err_status()`: `HALT_C2H_CTRL` to set.
        HaltC2h => "HALT_C2H_CTRL to set",
        /// `__pci_flush_txch()`: the hardware index to reach the host index.
        TxFlush(u8) => "TX channel {} to drain",
        /// `rtw89_pci_rst_bdram_be()`: `SET_BDRAM_BOUND` to clear.
        BdramBound => "SET_BDRAM_BOUND to clear",
        /// `rtw89_pci_ser_setting_be()`: `R_BE_REG_PL1_ISR` to clear (Linux
        /// only warns).
        PcieSerClear => "the PCIe SER status to clear",
        /// `rtw89_fw_download_main()` on BE: `rtw89_fw_check_rdy(RTW89_FWDL_CHECK_WCPU_FWDL_DONE)`.
        FwdlDone => "WLANCPU_FWDL_EN to clear",
        /// `rtw89_pci_ops_deinit()`: `info->ltr_set(rtwdev, false)`, whose
        /// result Linux ignores.
        LtrOff => "LTR off at deinit",
    }

    /// Arguments the driver rejected.
    pub enum Invalid {
        /// A ring length outside `2..=` the register field (and power of two where the chip needs it).
        RingSize(u32) => "a ring of {} descriptors",
        /// A ring or pool buffer is too small.
        BufferTooSmall { need: usize, have: usize } => "buffer of {have} bytes, need {need}",
        /// A ring buffer not aligned as the device needs.
        BufferMisaligned { align: u64 } => "buffer not {align}-byte aligned",
        /// The firmware file failed to parse.
        Firmware(FwError) => "firmware: {}",
        /// A TX channel this chip masks (`tx_dma_ch_mask`) or that is not a data channel.
        Channel(u8) => "TX channel {} not usable for this",
        /// A frame longer than its descriptor can describe.
        FrameTooLong(u32) => "frame of {} bytes too long for one descriptor",
        /// An H2C longer than a FWCMD slot.
        H2cTooLong(usize) => "H2C of {} bytes longer than a FWCMD slot",
        /// No free descriptor or WD page: reclaim and retry.
        RingFull => "no free descriptor",
        /// A slot index out of range or not owned by the caller.
        Slot(u16) => "slot {} not in use",
        /// An operation called in the wrong lifecycle state.
        State => "not valid in the current state",
        /// A `MAC_AX_ERR_*` set-error value above `MAC_AX_SET_ERR_MAX`.
        SetErr(u32) => "set-err-status value {:#x}",
    }

    /// What this driver or chip does not do.
    pub enum Unsupported {
        /// The PCI id is not in any rtw89 `*_id_table`.
        Device(hw::PciId) => "PCI device {} not in the rtw89 id tables",
        /// A sequence this crate has as a row for some chips but not this one.
        Sequence { chip: &'static str, what: &'static str } => "{what} for {chip}",
        /// A firmware header version other than 0 or 1.
        HeaderVersion(u8) => "firmware header version {}",
    }

    /// What the device or its firmware reported.
    pub enum Fault {
        /// `rtw89_fw_check_rdy()`: a download status other than ready
        /// (`RTW89_FWDL_CHECKSUM_FAIL`, `SECURITY_FAIL`, `CV_NOT_MATCH`, ..).
        Fwdl(u8) => "firmware download status {}",
        /// `rtw89_mac_enable_cpu_ax()`: the WCPU was already running (`-EFAULT`).
        CpuRunning => "WCPU already enabled",
        /// A C2H done-ack with a nonzero H2C return code.
        H2cReturn { class: u8, func: u8, code: u8 } => "H2C class {class:#x} func {func:#x} returned {code}",
        /// A hardware index beyond the ring (a corrupt or hostile device).
        BadIndex { ring: u8, idx: u16 } => "ring {ring} reported index {idx}",
        /// An RX buffer whose tag never matched (`rtw89_pci_validate_rx_tag()`).
        RxTag { want: u16, got: u16 } => "RX tag {got:#x}, expected {want:#x}",
        /// An RX buffer whose length or segment flags are impossible.
        RxFrame => "malformed RX buffer",
        /// The firmware raised a system error (`rtw89_mac_get_err_status()`).
        Firmware(u32) => "firmware error status {:#x}",
        /// An LTR register reads an error pattern (`rtw89_pci_ltr_is_err_reg_val()`).
        LtrRegister(u32) => "LTR register reads {:#x}",
        /// A release report for a channel or sequence the driver never used.
        Release { ch: u8, seq: u16 } => "release report for channel {ch} seq {seq}",
    }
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::string::ToString;

    #[test]
    fn messages() {
        let e: Error = Fault::Fwdl(2).into();
        assert_eq!(e.to_string(), "firmware download status 2");
        assert_eq!(e.kind(), hw::error::Kind::Device);
        assert_eq!(
            Wait::H2cDone { class: 3, func: 0 }.to_string(),
            "the done-ack of H2C class 0x3 func 0x0"
        );
        let e: Error = FwError::Truncated.into();
        assert_eq!(e.kind(), hw::error::Kind::Invalid);
    }
}
