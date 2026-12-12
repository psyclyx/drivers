//! The register map of the rtw88 PCIe functions (Linux `reg.h`, `pci.h`,
//! `mac.h`).
//!
//! Offsets are bytes from the start of the memory BAR (BAR2). Names match
//! Linux's `#define`s with the `REG_`/`RTK_PCI_` prefix dropped
//! (`REG_MCUFW_CTRL` is [`MCUFW_CTRL`], `RTK_PCI_TXBD_IDX_BEQ` is
//! [`TXBD_IDX_BEQ`]); bit names keep Linux's spelling in [`bits`] so a reader
//! can grep both trees for the same string.
//!
//! One map serves every chip: the 3081-CPU parts (RTL8822B, RTL8822C,
//! RTL8821C, RTL8814A) and the 8051-CPU RTL8723D share the PCIe DMA block
//! and differ only in which registers they use; a [`ChipInfo`](crate::chip::ChipInfo)
//! field says which. Where Linux gives one offset two names for the two CPU
//! families the map has the 3081 name and the other is an alias below.
//!
//! Interrupt masks and status words and the H2C mailboxes never publish
//! memory (`unordered`); every other write may, so the fence auditor checks
//! it.

#![allow(clippy::unreadable_literal)]

hw::regs! {
    /// System, MAC, firmware and PCIe DMA registers (`reg.h`, `pci.h`).
    pub map RTW88 {
        /// `REG_SYS_ISO_CTRL`.
        SYS_ISO_CTRL: u16 = 0x0000;
        /// `REG_SYS_FUNC_EN`: `FEN_BB_*`, and in its high byte `FEN_CPUEN`, `FEN_ELDR`.
        SYS_FUNC_EN: u16 = 0x0002;
        /// `REG_SYS_PW_CTRL`: the power state machine; `PFM_WOWL`.
        SYS_PW_CTRL: u16 = 0x0004;
        /// `REG_SYS_CLK_CTRL` (`REG_SYS_CLKR` on 8051 parts): `CPU_CLK_EN`, loader clocks.
        SYS_CLK_CTRL: u16 = 0x0008;
        /// `REG_RSV_CTRL`: `WLMCU_IOIF` in its second byte.
        RSV_CTRL: u16 = 0x001c;
        /// `REG_RF_CTRL`: `RF_EN`, `RF_RSTB`, `RF_SDM_RSTB`.
        RF_CTRL: u8 = 0x001f;
        /// `REG_ANAPARLDO_POW_MAC` (RTL8822C): `LDOE25_PON`.
        ANAPARLDO_POW_MAC: u8 = 0x0029;
        /// `REG_EFUSE_CTRL`: `EF_FLAG`, address 17:8, data 7:0.
        EFUSE_CTRL: u32 = 0x0030;
        /// `REG_LDO_EFUSE_CTRL`: e-fuse bank select, `LDO25_EN` in byte 3.
        LDO_EFUSE_CTRL: u32 = 0x0034;
        /// `REG_GPIO_MUXCFG`: `FSPI_EN`, `WLRFE_4_5_EN`, `EN_SIC`.
        GPIO_MUXCFG: u32 = 0x0040;
        /// `REG_LED_CFG`: `PAPE_SEL_EN`, `LNAON_SEL_EN`.
        LED_CFG: u32 = 0x004c;
        /// `REG_PAD_CTRL1`: `PAPE_WLBT_SEL`, `LNAON_WLBT_SEL`.
        PAD_CTRL1: u32 = 0x0064;
        /// `REG_HCI_OPT_CTRL`: `USB_SUS_DIS`.
        HCI_OPT_CTRL: u32 = 0x0074;
        /// `REG_LDO_SWR_CTRL` (8051 parts): LDO or switching regulator.
        LDO_SWR_CTRL: u8 = 0x007c;
        /// `REG_MCUFW_CTRL`: the firmware download and ready bits.
        MCUFW_CTRL: u32 = 0x0080;
        /// `REG_MCU_TST_CFG`: `VAL_FW_TRIGGER` after a firmware crash.
        MCU_TST_CFG: u8 = 0x0084;
        /// `REG_HIMR0` (`RTK_PCI_HIMR0`): DMA interrupt mask 0.
        HIMR0: u32 = 0x00b0, unordered;
        /// `RTK_PCI_HISR0`: DMA interrupt status 0 (write one to clear).
        HISR0: u32 = 0x00b4, unordered;
        /// `RTK_PCI_HIMR1`.
        HIMR1: u32 = 0x00b8, unordered;
        /// `RTK_PCI_HISR1`.
        HISR1: u32 = 0x00bc, unordered;
        /// `REG_EFUSE_ACCESS` (8051 parts, RTL8814A): `EFUSE_ACCESS_ON`.
        EFUSE_ACCESS: u8 = 0x00cf;
        /// `REG_WLRF1`: `WLRF1_BBRF_EN`.
        WLRF1: u32 = 0x00ec;
        /// `REG_SYS_CFG1`: cut version 15:12, `RF_TYPE_ID`, `RTL_ID`, `LDO`.
        SYS_CFG1: u32 = 0x00f0;
        /// `REG_SYS_STATUS1`.
        SYS_STATUS1: u32 = 0x00f4;
        /// `REG_CR`: MAC/DMA enables; `0xea` in its low byte while powered off.
        CR: u32 = 0x0100;
        /// `REG_TXDMA_PQ_MAP`: queue to priority-queue mapping.
        TXDMA_PQ_MAP: u16 = 0x010c;
        /// `REG_TRXFF_BNDY`.
        TRXFF_BNDY: u32 = 0x0114;
        /// `REG_RXFF_BNDY`.
        RXFF_BNDY: u32 = 0x011c;
        /// `REG_CPWM`.
        CPWM: u32 = 0x012c;
        /// `REG_FWIMR`.
        FWIMR: u32 = 0x0130, unordered;
        /// `REG_FWISR`.
        FWISR: u32 = 0x0134, unordered;
        /// `REG_C2HEVT`: a register-borne C2H (id, sequence, payload).
        C2HEVT: u32 = 0x01a0, array(4, 4);
        /// `REG_HMETFR`: which H2C mailbox the firmware still owns (3:0).
        HMETFR: u32 = 0x01cc, unordered;
        /// `REG_HMEBOX0..3`: the H2C mailboxes; writing one hands it to the firmware.
        HMEBOX: u32 = 0x01d0, array(4, 4), unordered;
        /// `REG_HMEBOX0_EX..3_EX`: each mailbox's second word.
        HMEBOX_EX: u32 = 0x01f0, array(4, 4), unordered;
        /// `REG_RQPN` (8051 parts): page numbers per queue.
        RQPN: u32 = 0x0200;
        /// `REG_FIFOPAGE_CTRL_2`: the beacon head page and `BCN_VALID_V1`.
        FIFOPAGE_CTRL_2: u32 = 0x0204;
        /// `REG_AUTO_LLT_V1` (`REG_DWBCN0_CTRL` on 8051 parts).
        AUTO_LLT_V1: u32 = 0x0208;
        /// `REG_TXDMA_OFFSET_CHK`.
        TXDMA_OFFSET_CHK: u32 = 0x020c;
        /// `REG_TXDMA_STATUS`: `PAGE_OVF`.
        TXDMA_STATUS: u32 = 0x0210;
        /// `REG_RQPN_NPQ` (8051 parts).
        RQPN_NPQ: u32 = 0x0214;
        /// `REG_AUTO_LLT` (8051 parts).
        AUTO_LLT: u32 = 0x0224;
        /// `REG_RQPN_CTRL_2`: `LD_RQPN`.
        RQPN_CTRL_2: u32 = 0x022c;
        /// `REG_FIFOPAGE_INFO_1..5`: reserved (15:0) and available (31:16) pages per priority queue.
        FIFOPAGE_INFO: u32 = 0x0230, array(5, 4);
        /// `REG_H2C_HEAD`: the H2C queue's start in the TX FIFO.
        H2C_HEAD: u32 = 0x0244;
        /// `REG_H2C_TAIL`.
        H2C_TAIL: u32 = 0x0248;
        /// `REG_H2C_READ_ADDR`.
        H2C_READ_ADDR: u32 = 0x024c;
        /// `REG_H2C_INFO`.
        H2C_INFO: u8 = 0x0254;
        /// `RTK_PCI_CTRL`: `RST_TRXDMA_INTF`, `RX_TAG_EN`.
        PCI_CTRL: u32 = 0x0300;
        /// `RTK_PCI_TXBD_DESA_BCNQ`: the beacon (reserved page) descriptor.
        TXBD_DESA_BCNQ: u32 = 0x0308;
        /// `RTK_PCI_TXBD_DESA_MGMTQ`.
        TXBD_DESA_MGMTQ: u32 = 0x0310;
        /// `RTK_PCI_TXBD_DESA_VOQ`.
        TXBD_DESA_VOQ: u32 = 0x0318;
        /// `RTK_PCI_TXBD_DESA_VIQ`.
        TXBD_DESA_VIQ: u32 = 0x0320;
        /// `RTK_PCI_TXBD_DESA_BEQ`.
        TXBD_DESA_BEQ: u32 = 0x0328;
        /// `RTK_PCI_TXBD_DESA_BKQ`.
        TXBD_DESA_BKQ: u32 = 0x0330;
        /// `RTK_PCI_RXBD_DESA_MPDUQ`.
        RXBD_DESA_MPDUQ: u32 = 0x0338;
        /// `RTK_PCI_TXBD_DESA_HI0Q`.
        TXBD_DESA_HI0Q: u32 = 0x0340;
        /// `RTK_PCI_TXBD_NUM_MGMTQ`.
        TXBD_NUM_MGMTQ: u16 = 0x0380;
        /// `RTK_PCI_TXBD_BCN_WORK`: `PCI_BCNQ_FLAG` (bit 4) starts the
        /// beacon-queue DMA; the high byte of `RXBD_NUM_MPDUQ`.
        TXBD_BCN_WORK: u8 = 0x0383;
        /// `RTK_PCI_RXBD_NUM_MPDUQ`.
        RXBD_NUM_MPDUQ: u16 = 0x0382;
        /// `RTK_PCI_TXBD_NUM_VOQ`.
        TXBD_NUM_VOQ: u16 = 0x0384;
        /// `RTK_PCI_TXBD_NUM_VIQ`.
        TXBD_NUM_VIQ: u16 = 0x0386;
        /// `RTK_PCI_TXBD_NUM_BEQ`.
        TXBD_NUM_BEQ: u16 = 0x0388;
        /// `RTK_PCI_TXBD_NUM_BKQ`.
        TXBD_NUM_BKQ: u16 = 0x038a;
        /// `RTK_PCI_TXBD_NUM_HI0Q`.
        TXBD_NUM_HI0Q: u16 = 0x038c;
        /// `RTK_PCI_TXBD_RWPTR_CLR`: every ring's indexes back to 0.
        TXBD_RWPTR_CLR: u32 = 0x039c;
        /// `RTK_PCI_TXBD_IDX_VOQ`: host index 11:0, device index 27:16.
        TXBD_IDX_VOQ: u32 = 0x03a0;
        /// `RTK_PCI_TXBD_IDX_VIQ`.
        TXBD_IDX_VIQ: u32 = 0x03a4;
        /// `RTK_PCI_TXBD_IDX_BEQ`.
        TXBD_IDX_BEQ: u32 = 0x03a8;
        /// `RTK_PCI_TXBD_IDX_BKQ`.
        TXBD_IDX_BKQ: u32 = 0x03ac;
        /// `RTK_PCI_TXBD_IDX_MGMTQ`.
        TXBD_IDX_MGMTQ: u32 = 0x03b0;
        /// `RTK_PCI_RXBD_IDX_MPDUQ`.
        RXBD_IDX_MPDUQ: u32 = 0x03b4;
        /// `RTK_PCI_TXBD_IDX_HI0Q`.
        TXBD_IDX_HI0Q: u32 = 0x03b8;
        /// The PCIe RPWM register (`rtwdev->hci.rpwm_addr`): the driver's power-mode request.
        PCIE_HRPWM: u8 = 0x03d9;
        /// The PCIe CPWM register (`rtwdev->hci.cpwm_addr`): the firmware's acknowledgement.
        PCIE_HCPWM: u8 = 0x03da;
        /// `REG_DBI_WDATA_V1`.
        DBI_WDATA_V1: u32 = 0x03e8;
        /// `REG_DBI_RDATA_V1`.
        DBI_RDATA_V1: u32 = 0x03ec;
        /// `REG_DBI_FLAG_V1`: address 11:2, write enables 15:12, `DBI_WFLAG`/`DBI_RFLAG`.
        DBI_FLAG_V1: u32 = 0x03f0;
        /// `REG_MDIO_V1`: the PHY data word.
        MDIO_V1: u32 = 0x03f4;
        /// `REG_PCIE_MIX_CFG`: the PHY address, page and `MDIO_WFLAG_V1`.
        PCIE_MIX_CFG: u32 = 0x03f8;
        /// `REG_HCI_MIX_CFG`: `PCIE_EMAC_PDN_AUX_TO_FAST_CLK`.
        HCI_MIX_CFG: u32 = 0x03fc;
        /// `REG_HWSEQ_CTRL` (8051 parts).
        HWSEQ_CTRL: u8 = 0x0423;
        /// `REG_FWHW_TXQ_CTRL`: `EN_BCNQ_DL`, `EN_WR_FREE_TAIL`.
        FWHW_TXQ_CTRL: u32 = 0x0420;
        /// `REG_BCNQ_BDNY_V1` (`REG_BCNQ_BDNY`, 8-bit, on 8051 parts).
        BCNQ_BDNY_V1: u16 = 0x0424;
        /// `REG_MGQ_BDNY` (8051 parts).
        MGQ_BDNY: u8 = 0x0425;
        /// `REG_BCNQ1_BDNY_V1`.
        BCNQ1_BDNY_V1: u16 = 0x0456;
        /// `REG_WMAC_LBK_BF_HD` (8051 parts).
        WMAC_LBK_BF_HD: u8 = 0x045d;
        /// `REG_BCN_CTRL`: `EN_BCN_FUNCTION`, `DIS_TSF_UDT`.
        BCN_CTRL: u8 = 0x0550;
        /// `REG_RCR`: `APP_PHYSTS`.
        RCR: u32 = 0x0608;
        /// `REG_RX_DRVINFO_SZ`.
        RX_DRVINFO_SZ: u8 = 0x060f;
        /// `REG_WMAC_OPTION_FUNCTION` (three words).
        WMAC_OPTION_FUNCTION: u32 = 0x07d0, array(3, 4);
        /// `REG_ANAPARSW_MAC_0`: `CF_L_V2` (RTL8822C, RFE type 5).
        ANAPARSW_MAC_0: u32 = 0x1010;
        /// `REG_CPU_DMEM_CON`: `WL_PLATFORM_RST`, `DDMA_EN`.
        CPU_DMEM_CON: u32 = 0x1080;
        /// `REG_HIMR3` (`RTK_PCI_HIMR3`, 3081 parts): `H2CDOK`.
        HIMR3: u32 = 0x10b8, unordered;
        /// `RTK_PCI_HISR3`.
        HISR3: u32 = 0x10bc, unordered;
        /// `REG_H2C_PKT_READADDR`: the firmware's H2C queue read pointer (17:0).
        H2C_PKT_READADDR: u32 = 0x10d0;
        /// `REG_H2C_PKT_WRITEADDR`: the H2C queue write pointer (17:0).
        H2C_PKT_WRITEADDR: u32 = 0x10d4;
        /// `REG_FW_DBG6`.
        FW_DBG6: u32 = 0x10f8;
        /// `REG_FW_DBG7`: the firmware key (31:8).
        FW_DBG7: u32 = 0x10fc;
        /// `REG_CR_EXT`.
        CR_EXT: u32 = 0x1100;
        /// `REG_DDMA_CH0SA`: the DDMA source (an OCP address).
        DDMA_CH0SA: u32 = 0x1200;
        /// `REG_DDMA_CH0DA`: the DDMA destination.
        DDMA_CH0DA: u32 = 0x1204;
        /// `REG_DDMA_CH0CTRL`: length, `OWN`, checksum control and status.
        DDMA_CH0CTRL: u32 = 0x1208;
        /// `RTK_PCI_TXBD_DESA_H2CQ` (3081 parts).
        TXBD_DESA_H2CQ: u32 = 0x1320;
        /// `RTK_PCI_TXBD_NUM_H2CQ`.
        TXBD_NUM_H2CQ: u16 = 0x1328;
        /// `RTK_PCI_TXBD_IDX_H2CQ`.
        TXBD_IDX_H2CQ: u32 = 0x132c;
        /// `RTK_PCI_TXBD_H2CQ_CSR` (`REG_H2CQ_CSR`): `CLR_H2CQ_*_IDX`, `H2CQ_FULL`.
        H2CQ_CSR: u32 = 0x1330;
        /// `REG_WL2LTECOEX_INDIRECT_ACCESS_CTRL_V1`: `LTECOEX_READY`.
        LTECOEX_CTRL: u32 = 0x1700;
        /// `REG_WL2LTECOEX_INDIRECT_ACCESS_WRITE_DATA_V1`.
        LTECOEX_WDATA: u32 = 0x1704;
        /// `REG_WL2LTECOEX_INDIRECT_ACCESS_READ_DATA_V1`.
        LTECOEX_RDATA: u32 = 0x1708;
    }
}

/// `REG_SYS_CLKR`: [`SYS_CLK_CTRL`] under its 8051 name.
pub const SYS_CLKR: hw::Reg<u16> = SYS_CLK_CTRL;
/// `REG_DWBCN0_CTRL`: [`AUTO_LLT_V1`] under its 8051 name (`BCN_VALID` at bit 16).
pub const DWBCN0_CTRL: hw::Reg<u32> = AUTO_LLT_V1;
/// `REG_BCNQ_BDNY` (8-bit, 8051 parts).
pub const BCNQ_BDNY: hw::Reg<u8> = hw::Reg::new(0x0424);
/// `REG_HMEBOX0` .. `REG_HMEBOX3`.
#[must_use]
pub const fn hmebox(n: u8) -> hw::Reg<u32> {
    HMEBOX.at(n as usize, 4)
}
/// `REG_HMEBOX0_EX` .. `REG_HMEBOX3_EX`.
#[must_use]
pub const fn hmebox_ex(n: u8) -> hw::Reg<u32> {
    HMEBOX_EX.at(n as usize, 4)
}
/// `REG_FIFOPAGE_INFO_1` .. `REG_FIFOPAGE_INFO_5` (`n` from 1).
#[must_use]
pub const fn fifopage_info(n: u8) -> hw::Reg<u32> {
    FIFOPAGE_INFO.at(n as usize - 1, 4)
}

/// Bit and field names, Linux spelling.
#[allow(missing_docs)]
pub mod bits {
    // REG_SYS_FUNC_EN
    pub const BIT_FEN_BB_GLB_RST: u16 = 1 << 1;
    pub const BIT_FEN_BB_RSTB: u16 = 1 << 0;
    pub const BIT_FEN_ELDR: u16 = 1 << 12;
    /// In the high byte (`REG_SYS_FUNC_EN + 1`).
    pub const BIT_FEN_CPUEN: u8 = 1 << 2;
    // REG_SYS_PW_CTRL
    pub const BIT_PFM_WOWL: u8 = 1 << 3;
    // REG_SYS_CLK_CTRL
    pub const BIT_CPU_CLK_EN: u16 = 1 << 14;
    pub const BIT_LOADER_CLK_EN: u16 = 1 << 5;
    pub const BIT_ANA8M: u16 = 1 << 1;
    // REG_RSV_CTRL (+1)
    pub const BIT_WLMCU_IOIF: u8 = 1 << 0;
    // REG_RF_CTRL
    pub const BIT_RF_SDM_RSTB: u8 = 1 << 2;
    pub const BIT_RF_RSTB: u8 = 1 << 1;
    pub const BIT_RF_EN: u8 = 1 << 0;
    // REG_EFUSE_CTRL
    pub const BIT_EF_FLAG: u32 = 1 << 31;
    pub const BIT_SHIFT_EF_ADDR: u32 = 8;
    pub const BIT_MASK_EF_ADDR: u32 = 0x3ff;
    pub const BIT_MASK_EF_DATA: u32 = 0xff;
    // REG_LDO_EFUSE_CTRL
    pub const BIT_MASK_EFUSE_BANK_SEL: u32 = (1 << 8) | (1 << 9);
    /// In byte 3 (`REG_LDO_EFUSE_CTRL + 3`).
    pub const BIT_LDO25_EN: u8 = 1 << 7;
    // REG_ANAPARLDO_POW_MAC
    pub const BIT_LDOE25_PON: u8 = 1 << 0;
    // REG_EFUSE_ACCESS
    pub const EFUSE_ACCESS_ON: u8 = 0x69;
    pub const EFUSE_ACCESS_OFF: u8 = 0x00;
    // REG_GPIO_MUXCFG
    pub const BIT_FSPI_EN: u32 = 1 << 19;
    pub const BIT_EN_SIC: u16 = 1 << 12;
    pub const BIT_WLRFE_4_5_EN: u32 = 1 << 2;
    // REG_LED_CFG
    pub const BIT_LNAON_SEL_EN: u32 = 1 << 26;
    pub const BIT_PAPE_SEL_EN: u32 = 1 << 25;
    // REG_PAD_CTRL1
    pub const BIT_PAPE_WLBT_SEL: u32 = 1 << 29;
    pub const BIT_LNAON_WLBT_SEL: u32 = 1 << 28;
    // REG_HCI_OPT_CTRL
    pub const BIT_USB_SUS_DIS: u32 = 1 << 8;
    // REG_LDO_SWR_CTRL
    pub const LDO_SEL: u8 = 0xc3;
    pub const SPS_SEL: u8 = 0x83;
    // REG_MCUFW_CTRL
    pub const BIT_BOOT_FSPI_EN: u32 = 1 << 20;
    pub const BIT_ROM_DLEN: u32 = 1 << 19;
    pub const BIT_ROM_PGE: u32 = 0x7 << 16;
    pub const BIT_SHIFT_ROM_PGE: u32 = 16;
    pub const BIT_FW_INIT_RDY: u32 = 1 << 15;
    pub const BIT_FW_DW_RDY: u32 = 1 << 14;
    pub const BIT_CPU_CLK_SEL: u32 = (1 << 12) | (1 << 13);
    pub const BIT_RPWM_TOGGLE: u8 = 1 << 7;
    pub const BIT_RAM_DL_SEL: u32 = 1 << 7;
    pub const BIT_DMEM_CHKSUM_OK: u32 = 1 << 6;
    pub const BIT_WINTINI_RDY: u32 = 1 << 6;
    pub const BIT_DMEM_DW_OK: u32 = 1 << 5;
    pub const BIT_IMEM_CHKSUM_OK: u32 = 1 << 4;
    pub const BIT_IMEM_DW_OK: u32 = 1 << 3;
    pub const BIT_FWDL_CHK_RPT: u32 = 1 << 2;
    pub const BIT_MCUFWDL_RDY: u32 = 1 << 1;
    pub const BIT_MCUFWDL_EN: u32 = 1 << 0;
    pub const BIT_CHECK_SUM_OK: u32 = (1 << 4) | (1 << 6);
    pub const FW_READY: u32 =
        BIT_FW_INIT_RDY | BIT_FW_DW_RDY | BIT_IMEM_DW_OK | BIT_DMEM_DW_OK | BIT_CHECK_SUM_OK;
    pub const FW_READY_LEGACY: u32 =
        BIT_MCUFWDL_RDY | BIT_FWDL_CHK_RPT | BIT_WINTINI_RDY | BIT_RAM_DL_SEL;
    pub const FW_READY_MASK: u32 = 0xffff & !BIT_CPU_CLK_SEL;
    /// `rtw_mac_power_switch()`: the value `REG_MCUFW_CTRL` reads while
    /// firmware is still resident.
    pub const FW_STILL_RESIDENT: u16 = 0xc078;
    // REG_MCU_TST_CFG
    pub const VAL_FW_TRIGGER: u8 = 0x1;
    // REG_SYS_CFG1
    pub const BIT_SHIFT_CHIP_VER: u32 = 12;
    pub const BIT_MASK_CHIP_VER: u32 = 0xf;
    pub const BIT_RF_TYPE_ID: u32 = 1 << 27;
    pub const BIT_LDO: u32 = 1 << 24;
    pub const BIT_RTL_ID: u32 = 1 << 23;
    // REG_WLRF1
    pub const BIT_WLRF1_BBRF_EN: u32 = (1 << 24) | (1 << 25) | (1 << 26);
    // REG_CR
    pub const BIT_ENSWBCN: u32 = 1 << 8;
    pub const BIT_MACRXEN: u32 = 1 << 7;
    pub const BIT_MACTXEN: u32 = 1 << 6;
    pub const BIT_SCHEDULE_EN: u32 = 1 << 5;
    pub const BIT_PROTOCOL_EN: u32 = 1 << 4;
    pub const BIT_RXDMA_EN: u32 = 1 << 3;
    pub const BIT_TXDMA_EN: u32 = 1 << 2;
    pub const BIT_HCI_RXDMA_EN: u32 = 1 << 1;
    pub const BIT_HCI_TXDMA_EN: u32 = 1 << 0;
    pub const MAC_TRX_ENABLE: u32 = BIT_HCI_TXDMA_EN
        | BIT_HCI_RXDMA_EN
        | BIT_TXDMA_EN
        | BIT_RXDMA_EN
        | BIT_PROTOCOL_EN
        | BIT_SCHEDULE_EN
        | BIT_MACTXEN
        | BIT_MACRXEN;
    /// `REG_CR` reads this in its low byte while the MAC is off.
    pub const CR_POWERED_OFF: u8 = 0xea;
    // REG_TXDMA_PQ_MAP
    pub const BIT_SHIFT_TXDMA_VOQ_MAP: u16 = 4;
    pub const BIT_SHIFT_TXDMA_VIQ_MAP: u16 = 6;
    pub const BIT_SHIFT_TXDMA_BEQ_MAP: u16 = 8;
    pub const BIT_SHIFT_TXDMA_BKQ_MAP: u16 = 10;
    pub const BIT_SHIFT_TXDMA_MGQ_MAP: u16 = 12;
    pub const BIT_SHIFT_TXDMA_HIQ_MAP: u16 = 14;
    // REG_FIFOPAGE_CTRL_2
    pub const BIT_BCN_VALID_V1: u16 = 1 << 15;
    pub const BIT_MASK_BCN_HEAD_1_V1: u16 = 0xfff;
    // REG_DWBCN0_CTRL (8051)
    pub const BIT_BCN_VALID: u32 = 1 << 16;
    // REG_AUTO_LLT_V1 / REG_AUTO_LLT
    pub const BIT_AUTO_INIT_LLT_V1: u8 = 1 << 0;
    pub const BIT_AUTO_INIT_LLT: u32 = 1 << 16;
    // REG_TXDMA_STATUS
    pub const BTI_PAGE_OVF: u32 = 1 << 2;
    // REG_RQPN_CTRL_2
    pub const BIT_LD_RQPN: u32 = 1 << 31;
    // REG_FWHW_TXQ_CTRL (byte 2)
    pub const BIT_EN_BCNQ_DL: u32 = 1 << 22;
    pub const BIT_EN_WR_FREE_TAIL: u32 = 1 << 20;
    // REG_BCN_CTRL
    pub const BIT_DIS_TSF_UDT: u8 = 1 << 4;
    pub const BIT_EN_BCN_FUNCTION: u8 = 1 << 3;
    // REG_RCR
    pub const BIT_APP_PHYSTS: u32 = 1 << 28;
    // REG_CPU_DMEM_CON
    pub const BIT_WL_PLATFORM_RST: u32 = 1 << 16;
    pub const BIT_DDMA_EN: u32 = 1 << 8;
    // REG_DDMA_CH0CTRL
    pub const BIT_DDMACH0_OWN: u32 = 1 << 31;
    pub const BIT_DDMACH0_CHKSUM_EN: u32 = 1 << 29;
    pub const BIT_DDMACH0_CHKSUM_STS: u32 = 1 << 27;
    pub const BIT_DDMACH0_DDMA_MODE: u32 = 1 << 26;
    pub const BIT_DDMACH0_RESET_CHKSUM_STS: u32 = 1 << 25;
    pub const BIT_DDMACH0_CHKSUM_CONT: u32 = 1 << 24;
    pub const BIT_MASK_DDMACH0_DLEN: u32 = 0x3ffff;
    // REG_FW_DBG7
    pub const FW_KEY_MASK: u32 = 0xffff_ff00;
    pub const ILLEGAL_KEY_GROUP: u32 = 0xfaaa_aa00;
    // REG_H2CQ_CSR
    pub const BIT_H2CQ_FULL: u32 = 1 << 31;
    pub const BIT_CLR_H2CQ_HOST_IDX: u32 = 1 << 16;
    pub const BIT_CLR_H2CQ_HW_IDX: u32 = 1 << 8;
    // RTK_PCI_CTRL
    pub const BIT_RST_TRXDMA_INTF: u32 = 1 << 20;
    pub const BIT_RX_TAG_EN: u32 = 1 << 15;
    // RTK_PCI_TXBD_BCN_WORK
    pub const BIT_PCI_BCNQ_FLAG: u8 = 1 << 4;
    // REG_DBI_FLAG_V1
    pub const BIT_DBI_RFLAG: u32 = 1 << 17;
    pub const BIT_DBI_WFLAG: u32 = 1 << 16;
    pub const BITS_DBI_WREN: u16 = 0xf << 12;
    pub const BITS_DBI_ADDR_MASK: u16 = 0x3ff << 2;
    // REG_PCIE_MIX_CFG
    pub const BITS_MDIO_ADDR_MASK: u8 = 0x1f;
    pub const BIT_MDIO_WFLAG_V1: u32 = 1 << 5;
    // REG_HCI_MIX_CFG
    pub const BIT_PCIE_EMAC_PDN_AUX_TO_FAST_CLK: u32 = 1 << 26;
    // REG_ANAPARSW_MAC_0
    pub const BIT_CF_L_V2: u32 = 0x3 << 28;
    // LTECOEX
    pub const LTECOEX_READY: u32 = 1 << 29;
    // PCIe DBI space (RTK_PCIE_LINK_CFG, RTK_PCIE_CLKDLY_CTRL)
    pub const RTK_PCIE_LINK_CFG: u16 = 0x0719;
    pub const BIT_CLKREQ_SW_EN: u8 = 1 << 4;
    pub const BIT_L1_SW_EN: u8 = 1 << 3;
    pub const BIT_CLKREQ_N_PAD: u8 = 1 << 0;
    pub const RTK_PCIE_CLKDLY_CTRL: u16 = 0x0725;
    // RPWM / CPWM (ps.h)
    pub const POWER_MODE_ACK: u8 = 1 << 6;
    pub const POWER_MODE_PG: u8 = 1 << 4;
    pub const POWER_TX_WAKE: u8 = 1 << 1;
    pub const POWER_MODE_LCLK: u8 = 1 << 0;
    // RX buffer descriptor index register (pci.h)
    pub const TRX_BD_IDX_MASK: u32 = 0xfff;
    pub const TRX_BD_HW_IDX_MASK: u32 = 0xfff << 16;
    pub const TRX_BD_HW_IDX_SHIFT: u32 = 16;
}

/// On-chip (OCP) addresses the DDMA engine copies between (`mac.h`).
pub mod ocp {
    /// `OCPBASE_TXBUF_88XX`: the TX FIFO, where reserved pages land.
    pub const TXBUF: u32 = 0x1878_0000;
    /// `OCPBASE_RXBUF_FW_88XX`.
    pub const RXBUF_FW: u32 = 0x1868_0000;
    /// `OCPBASE_DMEM_88XX`: data memory; anything below is instruction memory.
    pub const DMEM: u32 = 0x0020_0000;
    /// `OCPBASE_IMEM_88XX`.
    pub const IMEM: u32 = 0x0003_0000;
    /// `OCPBASE_EMEM_88XX`.
    pub const EMEM: u32 = 0x0010_0000;
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::regmap::lookup;

    #[test]
    fn the_beacon_doorbell_resolves_to_its_own_name() {
        assert_eq!(
            lookup(RTW88, 0x0383).map(|h| h.reg.name),
            Some("TXBD_BCN_WORK")
        );
        assert_eq!(
            lookup(RTW88, 0x0382).map(|h| h.reg.name),
            Some("RXBD_NUM_MPDUQ")
        );
        assert_eq!(
            lookup(RTW88, 0x01d8).map(|h| (h.reg.name, h.index)),
            Some(("HMEBOX", 2))
        );
        assert_eq!(hmebox_ex(3).offset, 0x01fc);
        assert_eq!(fifopage_info(5).offset, 0x0240);
        assert!(!lookup(RTW88, 0x00b0).unwrap().reg.ordered);
    }
}
