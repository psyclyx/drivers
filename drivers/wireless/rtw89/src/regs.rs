//! Register maps of the rtw89 PCIe functions (Linux `reg.h`, `pci.h`).
//!
//! Offsets are bytes from the start of the memory BAR (BAR2). Names match
//! Linux's `#define`s with the `R_AX_`/`R_BE_` prefix dropped where the map
//! already says which generation it is (`R_AX_PCIE_INIT_CFG1` is
//! [`PCIE_INIT_CFG1`]); bit names keep Linux's `B_AX_` spelling in the
//! [`bits`] module so a reader can grep both trees for the same string.
//!
//! Three maps, because the generations move the PCIe DMA block:
//!
//! * [`AX`]: the system, WCPU, MAC (DLE, HFC, H2C/C2H registers) and the
//!   first PCIe DMA layout (RTL8852A, RTL8852B, RTL8851B:
//!   `rtw89_pci_ch_dma_addr_set`);
//! * [`AX_V1`]: the HAXI layout of RTL8852C (`rtw89_pci_ch_dma_addr_set_v1`),
//!   whose offsets reuse the [`AX`] BDRAM range;
//! * [`BE`]: the RTL8922A DMA and interrupt block (`rtw89_pci_ch_dma_addr_set_be`).
//!
//! A chip's [`PciInfo`](crate::chip::PciInfo) row names the registers its
//! generation uses; code never branches on a chip id to find one. Interrupt
//! mask and status registers never publish memory (`unordered`).

hw::regs! {
    /// System, WCPU, MAC and PCIe (first DMA layout) registers of the AX
    /// generation (`reg.h`, `pci.h`).
    pub map AX {
        /// `R_AX_SYS_ISO_CTRL`: isolation and the `PWC_EV2EF` power cells.
        SYS_ISO_CTRL: u32 = 0x0000;
        /// `R_AX_SYS_FUNC_EN` (8-bit): baseband reset bits.
        SYS_FUNC_EN: u8 = 0x0002;
        /// `R_AX_SYS_PW_CTRL`: the power state machine (`APFN_ONMAC`, `RDY_SYSPWR`, ..).
        SYS_PW_CTRL: u32 = 0x0004;
        /// `R_AX_SYS_CLK_CTRL`: `CPU_CLK_EN`.
        SYS_CLK_CTRL: u32 = 0x0008;
        /// `R_AX_SYS_ADIE_PAD_PWR_CTRL`.
        SYS_ADIE_PAD_PWR_CTRL: u32 = 0x0018;
        /// `R_AX_AFE_LDO_CTRL`: `AON_OFF_PC_EN`.
        AFE_LDO_CTRL: u32 = 0x0020;
        /// `R_AX_SYS_SDIO_CTRL`: PCIe LDO/calibration controls despite the name.
        SYS_SDIO_CTRL: u32 = 0x0070;
        /// `R_AX_HCI_OPT_CTRL`: `BIT_WAKE_CTRL` (`rtw89_pci_power_wake_ax()`).
        HCI_OPT_CTRL: u32 = 0x0074;
        /// `R_AX_HCI_LDO_CTRL` (16-bit).
        HCI_LDO_CTRL: u16 = 0x007a;
        /// `R_AX_PLATFORM_ENABLE`: `PLATFORM_EN`, `WCPU_EN`, `AXIDMA_EN`.
        PLATFORM_ENABLE: u32 = 0x0088;
        /// `R_AX_WLLPS_CTRL`.
        WLLPS_CTRL: u32 = 0x0090;
        /// `R_AX_PMC_DBG_CTRL2`.
        PMC_DBG_CTRL2: u32 = 0x00cc;
        /// `R_AX_SYS_CFG1`: the cut version (`CHIP_VER`, bits 15:12).
        SYS_CFG1: u32 = 0x00f0;
        /// `R_AX_SYS_STATUS1`.
        SYS_STATUS1: u32 = 0x00f4;
        /// `R_AX_HALT_H2C_CTRL`: the driver's SER message trigger.
        HALT_H2C_CTRL: u32 = 0x0160;
        /// `R_AX_HALT_C2H_CTRL`: the firmware's SER message flag.
        HALT_C2H_CTRL: u32 = 0x0164;
        /// `R_AX_HALT_H2C`: the driver's SER message (`MAC_AX_ERR_L1_*`).
        HALT_H2C: u32 = 0x0168;
        /// `R_AX_HALT_C2H`: the firmware's error status (`MAC_AX_ERR_*`).
        HALT_C2H: u32 = 0x016c;
        /// `R_AX_HIMR0`: halt C2H / watchdog interrupt mask.
        HIMR0: u32 = 0x01a0, unordered;
        /// `R_AX_HISR0`: halt C2H / watchdog interrupt status (write one to clear).
        HISR0: u32 = 0x01a4, unordered;
        /// `R_AX_HIMR1`: GPIO interrupt mask (RTL8852C's `isrs[1]`).
        HIMR1: u32 = 0x01a8, unordered;
        /// `R_AX_HISR1`: GPIO interrupt status.
        HISR1: u32 = 0x01ac, unordered;
        /// `R_AX_WCPU_FW_CTRL`: firmware download handshake (`FWDL_STS`, `*_PATH_RDY`).
        WCPU_FW_CTRL: u32 = 0x01e0;
        /// `R_AX_BOOT_REASON` (16-bit).
        BOOT_REASON: u16 = 0x01e6;
        /// `R_AX_UDM0`: firmware status.
        UDM0: u32 = 0x01f0;
        /// `R_AX_UDM1`: firmware bad address and the H2C/C2H register counters.
        UDM1: u32 = 0x01f4;
        /// `R_AX_UDM2`: firmware EPC/RA.
        UDM2: u32 = 0x01f8;
        /// `R_AX_UDM3`: firmware misc.
        UDM3: u32 = 0x01fc;
        /// `R_AX_SPS_DIG_ON_CTRL0`.
        SPS_DIG_ON_CTRL0: u32 = 0x0200;
        /// `R_AX_SPS_ANA_ON_CTRL2` (16-bit).
        SPS_ANA_ON_CTRL2: u16 = 0x0228;
        /// `R_AX_WLAN_XTAL_SI_CTRL`: the crystal serial-interface window.
        WLAN_XTAL_SI_CTRL: u32 = 0x0270;
        /// `R_AX_EECS_EESK_FUNC_SEL`.
        EECS_EESK_FUNC_SEL: u32 = 0x02d8;
        /// `R_AX_SPS_DIG_OFF_CTRL0`.
        SPS_DIG_OFF_CTRL0: u32 = 0x0400;
        /// `R_AX_SEC_CTRL`.
        SEC_CTRL: u32 = 0x0c00;
        /// `R_AX_SYS_SWR_CTRL1`.
        SYS_SWR_CTRL1: u32 = 0x0010;
        /// `R_AX_SPSLDO_ON_CTRL1`.
        SPSLDO_ON_CTRL1: u32 = 0x0204;
        /// `R_AX_SPSANA_ON_CTRL1`.
        SPSANA_ON_CTRL1: u32 = 0x0224;
        /// `R_AX_WLAN_XTAL_SI_CONFIG`.
        WLAN_XTAL_SI_CONFIG: u32 = 0x0274;
        /// `R_AX_GPIO0_16_EECS_EESK_LED1_PULL_LOW_EN`.
        GPIO0_16_EECS_EESK_LED1_PULL_LOW_EN: u32 = 0x02e4;
        /// `R_AX_WLRF_CTRL`.
        WLRF_CTRL: u32 = 0x02f0;
        /// `R_AX_IC_PWR_STATE`: `WLMAC_PWR_STE` (bits 9:8).
        IC_PWR_STATE: u32 = 0x03f0;
        /// `R_AX_HCI_BG_CTRL`.
        HCI_BG_CTRL: u32 = 0x0078;
        /// `R_AX_FILTER_MODEL_ADDR`: the indirect window's address.
        FILTER_MODEL_ADDR: u32 = 0x0c04;
        /// `R_AX_PHYREG_SET` (8-bit).
        PHYREG_SET: u8 = 0x8040;
        /// `R_AX_HCI_FUNC_EN`: `HCI_TXDMA_EN`/`HCI_RXDMA_EN`.
        HCI_FUNC_EN: u32 = 0x8380;
        /// `R_AX_INDIR_ACCESS_ENTRY`: the indirect window's data.
        INDIR_ACCESS_ENTRY: u32 = 0x40000;

        // PCIe DMA, first layout (`rtw89_pci_ch_dma_addr_set`).
        /// `R_AX_PCIE_INIT_CFG1`: `RST_BDRAM`, `TXHCI_EN`/`RXHCI_EN`, burst sizes, trunc modes.
        PCIE_INIT_CFG1: u32 = 0x1000;
        /// `R_AX_PCIE_INIT_CFG2`: WD DMA intervals.
        PCIE_INIT_CFG2: u32 = 0x1004;
        /// `R_AX_PCIE_PS_CTRL`.
        PCIE_PS_CTRL: u32 = 0x1008;
        /// `R_AX_PCIE_DMA_STOP1`: per-channel TX DMA stop, `STOP_WPDMA`, `STOP_PCIEIO`.
        PCIE_DMA_STOP1: u32 = 0x1010;
        /// `R_AX_TXBD_RWPTR_CLR1`: clear TX ring indexes.
        TXBD_RWPTR_CLR1: u32 = 0x1014;
        /// `R_AX_RXBD_RWPTR_CLR`: clear RX ring indexes.
        RXBD_RWPTR_CLR: u32 = 0x1018;
        /// `R_AX_PCIE_DMA_BUSY1`.
        PCIE_DMA_BUSY1: u32 = 0x101c;
        /// `R_AX_RXQ_RXBD_NUM` (16-bit): RXQ ring length.
        RXQ_RXBD_NUM: u16 = 0x1020;
        /// `R_AX_RPQ_RXBD_NUM` (16-bit): RPQ ring length.
        RPQ_RXBD_NUM: u16 = 0x1022;
        /// `R_AX_ACH0_TXBD_NUM` .. `R_AX_CH9_TXBD_NUM` (16-bit).
        ACH0_TXBD_NUM: u16 = 0x1024, array(10, 2);
        /// `R_AX_CH12_TXBD_NUM` (16-bit): FWCMD ring length.
        CH12_TXBD_NUM: u16 = 0x1038;
        /// `R_AX_RXQ_RXBD_IDX`: host index (11:0) and hardware index (27:16).
        RXQ_RXBD_IDX: u32 = 0x1050;
        /// `R_AX_RPQ_RXBD_IDX`.
        RPQ_RXBD_IDX: u32 = 0x1054;
        /// `R_AX_ACH0_TXBD_IDX` .. `R_AX_CH9_TXBD_IDX`: the TX doorbells.
        ACH0_TXBD_IDX: u32 = 0x1058, array(10, 4);
        /// `R_AX_CH12_TXBD_IDX`: the FWCMD doorbell.
        CH12_TXBD_IDX: u32 = 0x1080;
        /// `R_AX_PCIE_HIMR00`: PCIe DMA interrupt mask.
        PCIE_HIMR00: u32 = 0x10b0, unordered;
        /// `R_AX_PCIE_HISR00`: PCIe DMA interrupt status (write one to clear).
        PCIE_HISR00: u32 = 0x10b4, unordered;
        /// `R_AX_INT_MIT_RX`.
        INT_MIT_RX: u32 = 0x10d4, unordered;
        /// `R_AX_RXQ_RXBD_DESA_L`.
        RXQ_RXBD_DESA_L: u32 = 0x1100;
        /// `R_AX_RXQ_RXBD_DESA_H`.
        RXQ_RXBD_DESA_H: u32 = 0x1104;
        /// `R_AX_RPQ_RXBD_DESA_L`.
        RPQ_RXBD_DESA_L: u32 = 0x1108;
        /// `R_AX_RPQ_RXBD_DESA_H`.
        RPQ_RXBD_DESA_H: u32 = 0x110c;
        /// `R_AX_ACH0_TXBD_DESA_L` .. `R_AX_CH9_TXBD_DESA_L`.
        ACH0_TXBD_DESA_L: u32 = 0x1110, array(10, 8);
        /// `R_AX_ACH0_TXBD_DESA_H` .. `R_AX_CH9_TXBD_DESA_H`.
        ACH0_TXBD_DESA_H: u32 = 0x1114, array(10, 8);
        /// `R_AX_CH12_TXBD_DESA_L`.
        CH12_TXBD_DESA_L: u32 = 0x1160;
        /// `R_AX_CH12_TXBD_DESA_H`.
        CH12_TXBD_DESA_H: u32 = 0x1164;
        /// `R_AX_PCIE_DBG_CTRL`.
        PCIE_DBG_CTRL: u32 = 0x11c0;
        /// `R_AX_DBG_ERR_FLAG`: `TX_STUCK`, `RX_STUCK`, `TXBD_LEN0`.
        DBG_ERR_FLAG: u32 = 0x11c4;
        /// `R_AX_LBC_WATCHDOG`.
        LBC_WATCHDOG: u32 = 0x11d8;
        /// `R_AX_ACH0_BDRAM_CTRL` .. `R_AX_CH9_BDRAM_CTRL`.
        ACH0_BDRAM_CTRL: u32 = 0x1200, array(10, 4);
        /// `R_AX_CH12_BDRAM_CTRL`.
        CH12_BDRAM_CTRL: u32 = 0x1228;
        /// `R_AX_PCIE_DMA_STOP2`: CH10/CH11 stop.
        PCIE_DMA_STOP2: u32 = 0x1310;
        /// `R_AX_TXBD_RWPTR_CLR2`.
        TXBD_RWPTR_CLR2: u32 = 0x1314;
        /// `R_AX_PCIE_DMA_BUSY2`.
        PCIE_DMA_BUSY2: u32 = 0x131c;
        /// `R_AX_CH10_BDRAM_CTRL`.
        CH10_BDRAM_CTRL: u32 = 0x1320;
        /// `R_AX_CH11_BDRAM_CTRL`.
        CH11_BDRAM_CTRL: u32 = 0x1324;
        /// `R_AX_CH10_TXBD_NUM` (16-bit).
        CH10_TXBD_NUM: u16 = 0x1338;
        /// `R_AX_CH11_TXBD_NUM` (16-bit).
        CH11_TXBD_NUM: u16 = 0x133a;
        /// `R_AX_CH10_TXBD_DESA_L`.
        CH10_TXBD_DESA_L: u32 = 0x1358;
        /// `R_AX_CH10_TXBD_DESA_H`.
        CH10_TXBD_DESA_H: u32 = 0x135c;
        /// `R_AX_CH11_TXBD_DESA_L`.
        CH11_TXBD_DESA_L: u32 = 0x1360;
        /// `R_AX_CH11_TXBD_DESA_H`.
        CH11_TXBD_DESA_H: u32 = 0x1364;
        /// `R_AX_CH10_TXBD_IDX`.
        CH10_TXBD_IDX: u32 = 0x137c;
        /// `R_AX_CH11_TXBD_IDX`.
        CH11_TXBD_IDX: u32 = 0x1380;
        /// `R_AX_PCIE_HIMR10`.
        PCIE_HIMR10: u32 = 0x13b0, unordered;
        /// `R_AX_PCIE_HISR10`.
        PCIE_HISR10: u32 = 0x13b4, unordered;
        /// `R_AX_PCIE_EXP_CTRL`: `MAX_TAG_NUM`, stuck debug.
        PCIE_EXP_CTRL: u32 = 0x13f0;
        /// `R_AX_MDIO_CFG` (16-bit): the PCIe PHY MDIO window.
        MDIO_CFG: u16 = 0x10a0;
        /// `R_AX_MDIO_WDATA` (16-bit).
        MDIO_WDATA: u16 = 0x10a4;
        /// `R_AX_MDIO_RDATA` (16-bit).
        MDIO_RDATA: u16 = 0x10a6;

        // MAC (DMAC).
        /// `R_AX_H2CREG_DATA0` .. `DATA3`: the register mailbox to the firmware.
        H2CREG_DATA0: u32 = 0x8140, array(4, 4);
        /// `R_AX_C2HREG_DATA0` .. `DATA3`: the register mailbox from the firmware.
        C2HREG_DATA0: u32 = 0x8150, array(4, 4);
        /// `R_AX_H2CREG_CTRL`: `H2CREG_TRIGGER`.
        H2CREG_CTRL: u32 = 0x8160;
        /// `R_AX_C2HREG_CTRL`: `C2HREG_TRIGGER`.
        C2HREG_CTRL: u32 = 0x8164;
        /// `R_AX_DMAC_FUNC_EN`.
        DMAC_FUNC_EN: u32 = 0x8400;
        /// `R_AX_DMAC_CLK_EN`.
        DMAC_CLK_EN: u32 = 0x8404;
        /// `R_AX_LTR_CTRL_0`.
        LTR_CTRL_0: u32 = 0x8410;
        /// `R_AX_LTR_CTRL_1`.
        LTR_CTRL_1: u32 = 0x8414;
        /// `R_AX_LTR_IDLE_LATENCY`.
        LTR_IDLE_LATENCY: u32 = 0x8418;
        /// `R_AX_LTR_ACTIVE_LATENCY`.
        LTR_ACTIVE_LATENCY: u32 = 0x841c;
        /// `R_AX_TX_ADDRESS_INFO_MODE_SETTING`: `HOST_ADDR_INFO_8B_SEL`.
        TX_ADDRESS_INFO_MODE_SETTING: u32 = 0x8810;
        /// `R_AX_HCI_FC_CTRL`: host flow control.
        HCI_FC_CTRL: u32 = 0x8a00;
        /// `R_AX_CH_PAGE_CTRL`: per-channel page pre-cost.
        CH_PAGE_CTRL: u32 = 0x8a04;
        /// `R_AX_WDE_PKTBUF_CFG`.
        WDE_PKTBUF_CFG: u32 = 0x8c08;
        /// `R_AX_WDE_QTA0_CFG` .. `QTA4_CFG`.
        WDE_QTA0_CFG: u32 = 0x8c40, array(5, 4);
        /// `R_AX_WDE_INI_STATUS`.
        WDE_INI_STATUS: u32 = 0x8d00;
        /// `R_AX_PLE_PKTBUF_CFG`.
        PLE_PKTBUF_CFG: u32 = 0x9008;
        /// `R_AX_PLE_QTA0_CFG` .. `QTA11_CFG`.
        PLE_QTA0_CFG: u32 = 0x9040, array(12, 4);
        /// `R_AX_PLE_INI_STATUS`.
        PLE_INI_STATUS: u32 = 0x9100;
        /// `R_AX_PKTIN_SETTING`: `WD_ADDR_INFO_LENGTH`.
        PKTIN_SETTING: u32 = 0x9a00;
        /// `R_AX_SYS_ISO_CTRL_EXTEND`: CMAC1 isolation and BB function enables (RTL8852C).
        SYS_ISO_CTRL_EXTEND: u32 = 0x0080;
        /// `R_AX_AFE_CTRL1`: CMAC1 power cuts (RTL8852C).
        AFE_CTRL1: u32 = 0x0024;
        /// `R_AX_LDO_AON_CTRL0`: `PD_REGU_L` (RTL8852C on a PCIe/USB pad).
        LDO_AON_CTRL0: u32 = 0x0218;
        /// `R_AX_LED1_FUNC_SEL`: the EESK pin mux (RTL8852C).
        LED1_FUNC_SEL: u32 = 0x02dc;
        /// `R_AX_AFE_OFF_CTRL1`: the RF LDO voltage selects (RTL8852C).
        AFE_OFF_CTRL1: u32 = 0x0444;
        /// `R_AX_CMAC_FUNC_EN`.
        CMAC_FUNC_EN: u32 = 0xc000;
    }
}

hw::regs! {
    /// The HAXI DMA layout of RTL8852C (`rtw89_pci_ch_dma_addr_set_v1`,
    /// `R_AX_HAXI_*`, `R_AX_*_V1`). Its offsets overlap the [`AX`] BDRAM
    /// range, so it is its own map.
    pub map AX_V1 {
        /// `R_AX_HAXI_INIT_CFG1`.
        HAXI_INIT_CFG1: u32 = 0x1000;
        /// `R_AX_HAXI_DMA_STOP1`.
        HAXI_DMA_STOP1: u32 = 0x1010;
        /// `R_AX_HAXI_DMA_BUSY1`.
        HAXI_DMA_BUSY1: u32 = 0x101c;
        /// `R_AX_HAXI_HIMR00`: AXI DMA interrupt mask.
        HAXI_HIMR00: u32 = 0x10b0, unordered;
        /// `R_AX_HAXI_HISR00`: AXI DMA interrupt status.
        HAXI_HISR00: u32 = 0x10b4, unordered;
        /// `R_AX_TXBD_RWPTR_CLR2_V1`.
        TXBD_RWPTR_CLR2_V1: u32 = 0x11c4;
        /// `R_AX_CH10_TXBD_IDX_V1`.
        CH10_TXBD_IDX_V1: u32 = 0x11d0;
        /// `R_AX_CH11_TXBD_IDX_V1`.
        CH11_TXBD_IDX_V1: u32 = 0x11d4;
        /// `R_AX_RXBD_RWPTR_CLR_V1`.
        RXBD_RWPTR_CLR_V1: u32 = 0x1200;
        /// `R_AX_HAXI_EXP_CTRL`.
        HAXI_EXP_CTRL: u32 = 0x1204;
        /// `R_AX_RXQ_RXBD_NUM_V1` (16-bit).
        RXQ_RXBD_NUM_V1: u16 = 0x1210;
        /// `R_AX_RPQ_RXBD_NUM_V1` (16-bit).
        RPQ_RXBD_NUM_V1: u16 = 0x1212;
        /// `R_AX_RXQ_RXBD_IDX_V1`.
        RXQ_RXBD_IDX_V1: u32 = 0x1218;
        /// `R_AX_RPQ_RXBD_IDX_V1`.
        RPQ_RXBD_IDX_V1: u32 = 0x121c;
        /// `R_AX_RXQ_RXBD_DESA_L_V1`.
        RXQ_RXBD_DESA_L_V1: u32 = 0x1220;
        /// `R_AX_RPQ_RXBD_DESA_L_V1`.
        RPQ_RXBD_DESA_L_V1: u32 = 0x1228;
        /// `R_AX_ACH0_TXBD_DESA_L_V1` .. `R_AX_CH9_TXBD_DESA_L_V1`.
        ACH0_TXBD_DESA_L_V1: u32 = 0x1230, array(10, 8);
        /// `R_AX_CH12_TXBD_DESA_L_V1`.
        CH12_TXBD_DESA_L_V1: u32 = 0x1280;
        /// `R_AX_ACH0_BDRAM_CTRL_V1` .. `R_AX_CH9_BDRAM_CTRL_V1`.
        ACH0_BDRAM_CTRL_V1: u32 = 0x1300, array(10, 4);
        /// `R_AX_CH12_BDRAM_CTRL_V1`.
        CH12_BDRAM_CTRL_V1: u32 = 0x1328;
        /// `R_AX_HAXI_DMA_STOP2`.
        HAXI_DMA_STOP2: u32 = 0x11c0;
        /// `R_AX_HAXI_DMA_BUSY2`.
        HAXI_DMA_BUSY2: u32 = 0x11c8;
        /// `R_AX_HAXI_DMA_BUSY3`.
        HAXI_DMA_BUSY3: u32 = 0x1208;
        /// `R_AX_CH10_BDRAM_CTRL_V1`.
        CH10_BDRAM_CTRL_V1: u32 = 0x1420;
        /// `R_AX_CH11_BDRAM_CTRL_V1`.
        CH11_BDRAM_CTRL_V1: u32 = 0x1424;
        /// `R_AX_CH10_TXBD_NUM_V1` (16-bit).
        CH10_TXBD_NUM_V1: u16 = 0x1438;
        /// `R_AX_CH11_TXBD_NUM_V1` (16-bit).
        CH11_TXBD_NUM_V1: u16 = 0x143a;
        /// `R_AX_CH10_TXBD_DESA_L_V1`.
        CH10_TXBD_DESA_L_V1: u32 = 0x1458;
        /// `R_AX_CH11_TXBD_DESA_L_V1`.
        CH11_TXBD_DESA_L_V1: u32 = 0x1460;
        /// `R_AX_PCIE_HIMR00_V1`: the indicator interrupt mask.
        PCIE_HIMR00_V1: u32 = 0x30b0, unordered;
        /// `R_AX_PCIE_HISR00_V1`: the indicator interrupt status.
        PCIE_HISR00_V1: u32 = 0x30b4, unordered;
    }
}

hw::regs! {
    /// The RTL8922A DMA and interrupt block (`rtw89_pci_ch_dma_addr_set_be`,
    /// `R_BE_*`).
    pub map BE {
        /// `R_BE_PCIE_HIMR0`: the indicator interrupt mask.
        BE_PCIE_HIMR0: u32 = 0x30b0, unordered;
        /// `R_BE_PCIE_HISR`: the indicator interrupt status.
        BE_PCIE_HISR: u32 = 0x30b4, unordered;
        /// `R_BE_PCIE_DMA_IMR_0_V1`.
        BE_PCIE_DMA_IMR_0_V1: u32 = 0x30b8, unordered;
        /// `R_BE_PCIE_DMA_ISR`.
        BE_PCIE_DMA_ISR: u32 = 0x30bc, unordered;
        /// `R_BE_HAXI_INIT_CFG1`.
        BE_HAXI_INIT_CFG1: u32 = 0xb000;
        /// `R_BE_HAXI_DMA_STOP1`.
        BE_HAXI_DMA_STOP1: u32 = 0xb010;
        /// `R_BE_HAXI_DMA_BUSY1`.
        BE_HAXI_DMA_BUSY1: u32 = 0xb01c;
        /// `R_BE_CH0_TXBD_NUM_V1` .. `R_BE_CH12_TXBD_NUM_V1` (16-bit).
        BE_CH0_TXBD_NUM_V1: u16 = 0xb030, array(13, 2);
        /// `R_BE_RXQ0_RXBD_NUM_V1` (16-bit).
        BE_RXQ0_RXBD_NUM_V1: u16 = 0xb050;
        /// `R_BE_RPQ0_RXBD_NUM_V1` (16-bit).
        BE_RPQ0_RXBD_NUM_V1: u16 = 0xb052;
        /// `R_BE_HAXI_HIMR00`.
        BE_HAXI_HIMR00: u32 = 0xb0b0, unordered;
        /// `R_BE_HAXI_HISR00`.
        BE_HAXI_HISR00: u32 = 0xb0b4, unordered;
        /// `R_BE_CH0_TXBD_IDX_V1` .. `R_BE_CH12_TXBD_IDX_V1`.
        BE_CH0_TXBD_IDX_V1: u32 = 0xb100, array(13, 4);
        /// `R_BE_RXQ0_RXBD_IDX_V1`.
        BE_RXQ0_RXBD_IDX_V1: u32 = 0xb160;
        /// `R_BE_RPQ0_RXBD_IDX_V1`.
        BE_RPQ0_RXBD_IDX_V1: u32 = 0xb164;
        /// `R_BE_CH0_TXBD_DESA_L_V1` .. `R_BE_CH12_TXBD_DESA_L_V1`.
        BE_CH0_TXBD_DESA_L_V1: u32 = 0xb200, array(13, 8);
        /// `R_BE_RXQ0_RXBD_DESA_L_V1`.
        BE_RXQ0_RXBD_DESA_L_V1: u32 = 0xb300;
        /// `R_BE_RPQ0_RXBD_DESA_L_V1`.
        BE_RPQ0_RXBD_DESA_L_V1: u32 = 0xb308;

        // System and power (`reg.h`). The registers RTL8922A shares with
        // AX at the same offset and bit (`SYS_PW_CTRL`, `WCPU_FW_CTRL`'s
        // address, the halt and UDM registers, the XTAL SI window,
        // `DMAC_FUNC_EN`, the DLE status) are read through the [`AX`] names.
        /// `R_BE_SYS_PAGE_CLK_GATED`: PERST debounce, PCIe low-power clocks.
        BE_SYS_PAGE_CLK_GATED: u32 = 0x000c;
        /// `R_BE_ANAPAR_POW_MAC` (8-bit): the MAC LDO ports.
        BE_ANAPAR_POW_MAC: u8 = 0x0016;
        /// `R_BE_GPIO_MUXCFG`: `BOOT_MODE`.
        BE_GPIO_MUXCFG: u32 = 0x0040;
        /// `R_BE_FEN_RST_ENABLE`: BB resets, AD/DA isolation.
        BE_FEN_RST_ENABLE: u32 = 0x0084;
        /// `R_BE_WLRESUME_CTRL`: `LPSROP_CMAC0`/`_CMAC1`.
        BE_WLRESUME_CTRL: u32 = 0x0094;
        /// `R_BE_SYSON_FSM_MON`: the WLAN power FSM (`rtw89_mac_reset_pwr_state_be()`).
        BE_SYSON_FSM_MON: u32 = 0x00a0;
        /// `R_BE_EFUSE_CTRL_2_V1`: `R_SYM_AUTOLOAD_WITH_PMC_SEL`.
        BE_EFUSE_CTRL_2_V1: u32 = 0x00a4;
        /// `R_BE_SYS_CFG5`: watchdog wake sources.
        BE_SYS_CFG5: u32 = 0x0170;
        /// `R_BE_SECURE_BOOT_MALLOC_INFO`.
        BE_SECURE_BOOT_MALLOC_INFO: u32 = 0x0184;
        /// `R_BE_FW_AUTO_CAL_DELAY`.
        BE_FW_AUTO_CAL_DELAY: u32 = 0x0188;
        /// `R_BE_AFE_ON_CTRL1`: the 960 MHz clock monitor.
        BE_AFE_ON_CTRL1: u32 = 0x0244;
        /// `R_BE_DCPU_PLATFORM_ENABLE`.
        BE_DCPU_PLATFORM_ENABLE: u32 = 0x0888;
        /// `R_BE_HCI_FUNC_EN`: `HCI_TXDMA_EN`/`HCI_RXDMA_EN`.
        BE_HCI_FUNC_EN: u32 = 0x7880;
        /// `R_BE_BOOT_DBG`.
        BE_BOOT_DBG: u32 = 0x78f0;
        /// `R_BE_LTR_CTRL_0`.
        BE_LTR_CTRL_0: u32 = 0x8410;
        /// `R_BE_LTR_CFG_0`.
        BE_LTR_CFG_0: u32 = 0x8414;
        /// `R_BE_LTR_CFG_1`.
        BE_LTR_CFG_1: u32 = 0x8418;
        /// `R_BE_DMAC_TABLE_CTRL`: `DMAC_ADDR_MODE`.
        BE_DMAC_TABLE_CTRL: u32 = 0x8420;
        /// `R_BE_DMAC_SYS_CR32B`: the BB/PHY DMAC system bits.
        BE_DMAC_SYS_CR32B: u32 = 0x842c;
        /// `R_BE_RX_APPEND_MODE`.
        BE_RX_APPEND_MODE: u32 = 0x8920;
        /// `R_BE_CMAC_SHARE_FUNC_EN`.
        BE_CMAC_SHARE_FUNC_EN: u32 = 0xe000;
        /// `R_BE_CMAC_FUNC_EN`.
        BE_CMAC_FUNC_EN: u32 = 0x10000;

        // Host flow control (`R_BE_HCI_FC_*`).
        /// `R_BE_HCI_FC_CTRL`.
        BE_HCI_FC_CTRL: u32 = 0xb700;
        /// `R_BE_CH_PAGE_CTRL`.
        BE_CH_PAGE_CTRL: u32 = 0xb704;

        // HAXI DMA block (`pci.h`, `reg.h`).
        /// `R_BE_TXBD_RWPTR_CLR1`: clear TX ring indexes (bit per channel).
        BE_TXBD_RWPTR_CLR1: u32 = 0xb014;
        /// `R_BE_RXBD_RWPTR_CLR1_V1`: clear RX ring indexes.
        BE_RXBD_RWPTR_CLR1_V1: u32 = 0xb018;
        /// `R_BE_HAXI_EXP_CTRL_V1`: `MAX_TAG_NUM`.
        BE_HAXI_EXP_CTRL_V1: u32 = 0xb020;
        /// `R_BE_HAXI_MST_WDT_TIMEOUT_SEL_V1`.
        BE_HAXI_MST_WDT_TIMEOUT_SEL_V1: u32 = 0xb02c;

        // PCIe glue (`pci.h`).
        /// `R_BE_PCIE_FRZ_CLK`: `PCIE_EN_AUX_CLK`.
        BE_PCIE_FRZ_CLK: u32 = 0x3004;
        /// `R_BE_PCIE_PS_CTRL`: `CMAC_EXIT_L1_EN`.
        BE_PCIE_PS_CTRL: u32 = 0x3008;
        /// `R_BE_PCIE_LAT_CTRL`: `SYM_AUX_CLK_SEL`.
        BE_PCIE_LAT_CTRL: u32 = 0x3044;
        /// `R_BE_WLAN_WDT_TMR`: an IO recovery timer.
        BE_WLAN_WDT_TMR: u32 = 0x3054;
        /// `R_BE_AXIDMA_WDT_TMR`.
        BE_AXIDMA_WDT_TMR: u32 = 0x3060;
        /// `R_BE_AON_WDT_TMR`.
        BE_AON_WDT_TMR: u32 = 0x306c;
        /// `R_BE_LOCAL_WDT_TMR`.
        BE_LOCAL_WDT_TMR: u32 = 0x3084;
        /// `R_BE_MDIO_WDT_TMR`.
        BE_MDIO_WDT_TMR: u32 = 0x3090;
        /// `R_BE_LA_MODE_WDT_TMR`.
        BE_LA_MODE_WDT_TMR: u32 = 0x309c;
        /// `R_BE_L1_2_CTRL_HCILDO`.
        BE_L1_2_CTRL_HCILDO: u32 = 0x3110;
        /// `R_BE_PL1_DBG_INFO`.
        BE_PL1_DBG_INFO: u32 = 0x3120;
        /// `R_BE_WDT_AR_TMR`.
        BE_WDT_AR_TMR: u32 = 0x3144;
        /// `R_BE_WDT_AW_TMR`.
        BE_WDT_AW_TMR: u32 = 0x3150;
        /// `R_BE_WDT_W_TMR`.
        BE_WDT_W_TMR: u32 = 0x315c;
        /// `R_BE_WDT_B_TMR`.
        BE_WDT_B_TMR: u32 = 0x3164;
        /// `R_BE_WDT_R_TMR`.
        BE_WDT_R_TMR: u32 = 0x316c;
        /// `R_BE_PCIE_MIT0_TMR`: RX interrupt mitigation timer unit.
        BE_PCIE_MIT0_TMR: u32 = 0x3330, unordered;
        /// `R_BE_PCIE_MIT0_CNT`: RX interrupt mitigation counts.
        BE_PCIE_MIT0_CNT: u32 = 0x3334, unordered;
        /// `R_BE_SER_PL1_CTRL`: PCIe SER.
        BE_SER_PL1_CTRL: u32 = 0x34a8;
        /// `R_BE_REG_PL1_MASK`.
        BE_REG_PL1_MASK: u32 = 0x34b0, unordered;
        /// `R_BE_REG_PL1_ISR`.
        BE_REG_PL1_ISR: u32 = 0x34b4, unordered;
        /// `R_BE_LTR_DECISION_CTRL_V1`.
        BE_LTR_DECISION_CTRL_V1: u32 = 0x3610;
        /// `R_BE_LTR_LATENCY_IDX0_V1`.
        BE_LTR_LATENCY_IDX0_V1: u32 = 0x3614;
        /// `R_BE_LTR_LATENCY_IDX1_V1`.
        BE_LTR_LATENCY_IDX1_V1: u32 = 0x3618;
        /// `R_BE_LTR_LATENCY_IDX3_V1`.
        BE_LTR_LATENCY_IDX3_V1: u32 = 0x3620;
    }
}

/// Bits of the registers above, by Linux name.
#[allow(missing_docs)]
pub mod bits {
    // R_AX_SYS_ISO_CTRL
    pub const B_AX_PWC_EV2EF_B15: u32 = 1 << 15;
    pub const B_AX_PWC_EV2EF_B14: u32 = 1 << 14;
    pub const B_AX_ISO_EB2CORE: u32 = 1 << 8;
    // R_AX_SYS_FUNC_EN
    pub const B_AX_FEN_BB_GLB_RSTN: u8 = 1 << 1;
    pub const B_AX_FEN_BBRSTB: u8 = 1 << 0;
    // R_AX_SYS_PW_CTRL
    pub const B_AX_DIS_WLBT_PDNSUSEN_SOPC: u32 = 1 << 18;
    pub const B_AX_RDY_SYSPWR: u32 = 1 << 17;
    pub const B_AX_EN_WLON: u32 = 1 << 16;
    pub const B_AX_APDM_HPDN: u32 = 1 << 15;
    pub const B_AX_PSUS_OFF_CAPC_EN: u32 = 1 << 14;
    pub const B_AX_AFSM_PCIE_SUS_EN: u32 = 1 << 12;
    pub const B_AX_AFSM_WLSUS_EN: u32 = 1 << 11;
    pub const B_AX_APFM_SWLPS: u32 = 1 << 10;
    pub const B_AX_APFM_OFFMAC: u32 = 1 << 9;
    pub const B_AX_APFN_ONMAC: u32 = 1 << 8;
    // R_AX_SYS_CLK_CTRL
    pub const B_AX_CPU_CLK_EN: u32 = 1 << 14;
    // R_AX_SYS_ADIE_PAD_PWR_CTRL
    pub const B_AX_SYM_PADPDN_WL_PTA_1P3: u32 = 1 << 6;
    pub const B_AX_SYM_PADPDN_WL_RFC_1P3: u32 = 1 << 5;
    // R_AX_AFE_LDO_CTRL
    pub const B_AX_AON_OFF_PC_EN: u32 = 1 << 23;
    // R_AX_SYS_SDIO_CTRL
    pub const B_AX_PCIE_DIS_L2_CTRL_LDO_HCI: u32 = 1 << 15;
    pub const B_AX_PCIE_DIS_WLSUS_AFT_PDN: u32 = 1 << 14;
    pub const B_AX_PCIE_CALIB_EN_V1: u32 = 1 << 12;
    // R_AX_HCI_OPT_CTRL
    pub const BIT_WAKE_CTRL: u32 = 1 << 5;
    // R_AX_PLATFORM_ENABLE
    pub const B_AX_AXIDMA_EN: u32 = 1 << 3;
    pub const B_AX_WCPU_EN: u32 = 1 << 1;
    pub const B_AX_PLATFORM_EN: u32 = 1 << 0;
    // R_AX_WLLPS_CTRL
    pub const B_AX_DIS_WLBT_LPSEN_LOPC: u32 = 1 << 1;
    // R_AX_PMC_DBG_CTRL2
    pub const B_AX_SYSON_DIS_PMCR_AX_WRMSK: u32 = 1 << 2;
    // R_AX_SYS_CFG1
    pub const B_AX_CHIP_VER_SHIFT: u32 = 12;
    pub const B_AX_CHIP_VER_MASK: u32 = 0xf << 12;
    // R_AX_HALT_H2C_CTRL
    pub const B_AX_HALT_H2C_TRIGGER: u32 = 1 << 0;
    // R_AX_HIMR0 / R_AX_HISR0
    pub const B_AX_WDT_TIMEOUT_INT_EN: u32 = 1 << 22;
    pub const B_AX_HALT_C2H_INT_EN: u32 = 1 << 21;
    // R_AX_HIMR1 / R_AX_HISR1
    pub const B_AX_GPIO18_INT_EN: u32 = 1 << 2;
    // R_AX_WCPU_FW_CTRL
    pub const B_AX_WCPU_FWDL_STS_SHIFT: u32 = 5;
    pub const B_AX_WCPU_FWDL_STS_MASK: u32 = 0x7 << 5;
    pub const B_AX_FWDL_PATH_RDY: u32 = 1 << 2;
    pub const B_AX_H2C_PATH_RDY: u32 = 1 << 1;
    pub const B_AX_WCPU_FWDL_EN: u32 = 1 << 0;
    // R_AX_BOOT_REASON
    pub const B_AX_BOOT_REASON_MASK: u16 = 0x7;
    // R_AX_UDM1 (byte 1): the H2C/C2H register counters
    pub const B_AX_UDM1_HALMAC_C2H_ENQ_CNT_MASK: u32 = 0xf << 12;
    pub const B_AX_UDM1_HALMAC_H2C_DEQ_CNT_MASK: u32 = 0xf << 8;
    // R_AX_SPS_DIG_ON_CTRL0
    pub const B_AX_VREFPFM_L_MASK: u32 = 0xf << 22;
    pub const B_AX_VOL_L1_MASK: u32 = 0xf;
    // R_AX_SPS_ANA_ON_CTRL2
    pub const RTL8852B_DEFAULT_SPS_ANA: u16 = 0x4f42;
    // R_AX_SPS_DIG_OFF_CTRL0
    pub const B_AX_R1_L1_MASK: u32 = 0x3 << 6;
    pub const B_AX_C3_L1_MASK: u32 = 0x3 << 4;
    pub const B_AX_C2_L1_MASK: u32 = 0x3 << 2;
    pub const B_AX_C1_L1_MASK: u32 = 0x3;
    // R_AX_HCI_LDO_CTRL
    pub const B_AX_R_AX_VADJ_MASK: u16 = 0xf;
    // R_AX_WLAN_XTAL_SI_CTRL
    pub const B_AX_WL_XTAL_SI_CMD_POLL: u32 = 1 << 31;
    pub const B_AX_WL_XTAL_SI_MODE_SHIFT: u32 = 24;
    pub const B_AX_WL_XTAL_SI_BITMASK_SHIFT: u32 = 16;
    pub const B_AX_WL_XTAL_SI_DATA_SHIFT: u32 = 8;
    pub const XTAL_SI_NORMAL_WRITE: u32 = 0x00;
    // R_AX_EECS_EESK_FUNC_SEL
    pub const B_AX_PINMUX_EESK_FUNC_SEL_MASK: u32 = 0xf << 4;
    pub const PINMUX_EESK_FUNC_SEL_BT_LOG: u32 = 0x1;
    // R_AX_SEC_CTRL
    pub const B_AX_SEC_IDMEM_SIZE_CONFIG_MASK: u32 = 0x3 << 16;

    // R_AX_PCIE_INIT_CFG1
    pub const B_AX_PCIE_RXRST_KEEP_REG: u32 = 1 << 23;
    pub const B_AX_PCIE_TXRST_KEEP_REG: u32 = 1 << 22;
    pub const B_AX_RXBD_MODE: u32 = 1 << 18;
    pub const B_AX_PCIE_MAX_RXDMA_MASK: u32 = 0x7 << 14;
    pub const B_AX_RXHCI_EN: u32 = 1 << 13;
    pub const B_AX_LATENCY_CONTROL: u32 = 1 << 12;
    pub const B_AX_TXHCI_EN: u32 = 1 << 11;
    pub const B_AX_PCIE_MAX_TXDMA_MASK: u32 = 0x7 << 8;
    pub const B_AX_TX_TRUNC_MODE: u32 = 1 << 5;
    pub const B_AX_RX_TRUNC_MODE: u32 = 1 << 4;
    pub const B_AX_RST_BDRAM: u32 = 1 << 3;
    pub const B_AX_DIS_RXDMA_PRE: u32 = 1 << 2;
    // R_AX_PCIE_INIT_CFG2
    pub const B_AX_WD_ITVL_IDLE: u32 = 0xf << 24;
    pub const B_AX_WD_ITVL_ACT: u32 = 0xf << 16;
    // R_AX_PCIE_PS_CTRL
    pub const B_AX_L1OFF_PWR_OFF_EN: u32 = 1 << 5;
    // R_AX_PCIE_DMA_STOP1
    pub const B_AX_STOP_PCIEIO: u32 = 1 << 20;
    pub const B_AX_STOP_WPDMA: u32 = 1 << 19;
    pub const B_AX_STOP_CH12: u32 = 1 << 18;
    pub const B_AX_STOP_CH9: u32 = 1 << 17;
    pub const B_AX_STOP_CH8: u32 = 1 << 16;
    pub const B_AX_STOP_ACH0: u32 = 1 << 8;
    pub const B_AX_STOP_RPQ: u32 = 1 << 1;
    pub const B_AX_STOP_RXQ: u32 = 1 << 0;
    /// `B_AX_TX_STOP1_MASK`: every TX channel of a dual-band part.
    pub const B_AX_TX_STOP1_MASK: u32 = 0x7ff << 8;
    /// `B_AX_TX_STOP1_MASK_V1`: ACH0..3, CH8, CH9, CH12 (single band).
    pub const B_AX_TX_STOP1_MASK_V1: u32 = (0xf << 8) | (0x7 << 16);
    // R_AX_PCIE_DMA_STOP2
    pub const B_AX_TX_STOP2_ALL: u32 = 0x3;
    // R_AX_TXBD_RWPTR_CLR1
    pub const B_AX_CLR_CH12_IDX: u32 = 1 << 10;
    pub const B_AX_CLR_CH9_IDX: u32 = 1 << 9;
    pub const B_AX_CLR_CH8_IDX: u32 = 1 << 8;
    /// `B_AX_CLR_ACH0_IDX` .. `B_AX_CLR_ACH3_IDX`.
    pub const B_AX_CLR_ACH0_3_IDX: u32 = 0xf;
    /// `B_AX_CLR_ACH4_IDX` .. `B_AX_CLR_ACH7_IDX`.
    pub const B_AX_CLR_ACH4_7_IDX: u32 = 0xf << 4;
    // R_AX_RXBD_RWPTR_CLR
    pub const B_AX_CLR_RPQ_IDX: u32 = 1 << 1;
    pub const B_AX_CLR_RXQ_IDX: u32 = 1 << 0;
    // R_AX_TXBD_RWPTR_CLR2
    pub const B_AX_CLR_CH11_IDX: u32 = 1 << 1;
    pub const B_AX_CLR_CH10_IDX: u32 = 1 << 0;
    // R_AX_PCIE_DMA_BUSY1
    pub const B_AX_PCIEIO_RX_BUSY: u32 = 1 << 22;
    pub const B_AX_PCIEIO_TX_BUSY: u32 = 1 << 21;
    pub const B_AX_PCIEIO_BUSY: u32 = 1 << 20;
    pub const B_AX_RPQ_BUSY: u32 = 1 << 1;
    pub const B_AX_RXQ_BUSY: u32 = 1 << 0;
    /// `DMA_BUSY1_CHECK`: every TX channel of a dual-band part.
    pub const DMA_BUSY1_CHECK: u32 = 0x7ff << 8;
    /// `DMA_BUSY1_CHECK_V1`: ACH0..3, CH8, CH9, CH12.
    pub const DMA_BUSY1_CHECK_V1: u32 = (0xf << 8) | (0x7 << 16);
    // R_AX_PCIE_DMA_BUSY2
    pub const B_AX_CH11_BUSY: u32 = 1 << 1;
    pub const B_AX_CH10_BUSY: u32 = 1 << 0;
    /// `TXBD_HW_IDX_MASK`: the device's read pointer in an `*_TXBD_IDX`/`*_RXBD_IDX` register.
    pub const TXBD_HW_IDX_SHIFT: u32 = 16;
    pub const TXBD_HW_IDX_MASK: u32 = 0xfff << 16;
    /// `TXBD_HOST_IDX_MASK`: the host's write pointer.
    pub const TXBD_HOST_IDX_MASK: u32 = 0xfff;
    /// `BDRAM_SIDX_MASK` / `BDRAM_MAX_MASK` / `BDRAM_MIN_MASK` shifts.
    pub const BDRAM_SIDX_SHIFT: u32 = 0;
    pub const BDRAM_MAX_SHIFT: u32 = 8;
    pub const BDRAM_MIN_SHIFT: u32 = 16;
    // R_AX_PCIE_HIMR00 / R_AX_PCIE_HISR00
    pub const B_AX_HS0ISR_IND_INT_EN: u32 = 1 << 24;
    pub const B_AX_HS0ISR_IND_INT_EN_WKARND: u32 = 1 << 23;
    pub const B_AX_RPQBD_FULL_INT_EN: u32 = 1 << 20;
    pub const B_AX_RDU_INT_EN: u32 = 1 << 19;
    pub const B_AX_RXDMA_STUCK_INT_EN: u32 = 1 << 18;
    pub const B_AX_TXDMA_STUCK_INT_EN: u32 = 1 << 17;
    pub const B_AX_RPQDMA_INT_EN: u32 = 1 << 2;
    pub const B_AX_RXP1DMA_INT_EN: u32 = 1 << 1;
    pub const B_AX_RXDMA_INT_EN: u32 = 1 << 0;
    // R_AX_PCIE_HIMR10
    pub const B_AX_HC10ISR_IND_INT_EN: u32 = 1 << 28;
    // R_AX_PCIE_HIMR00_V1 (RTL8852C indicator)
    pub const B_AX_HCI_AXIDMA_INT_EN: u32 = 1 << 29;
    pub const B_AX_HS1ISR_IND_INT_EN: u32 = 1 << 25;
    // R_AX_DBG_ERR_FLAG
    pub const B_AX_RX_STUCK: u32 = 1 << 22;
    pub const B_AX_TX_STUCK: u32 = 1 << 21;
    pub const B_AX_PCIE_TXBD_LEN0: u32 = 1 << 1;
    // R_AX_PCIE_DBG_CTRL / R_AX_PCIE_EXP_CTRL
    pub const B_AX_ASFF_FULL_NO_STK: u32 = 1 << 1;
    pub const B_AX_EN_STUCK_DBG: u32 = 1 << 0;
    pub const B_AX_EN_CHKDSC_NO_RX_STUCK: u32 = 1 << 20;
    pub const B_AX_MAX_TAG_NUM: u32 = 0x7 << 16;
    pub const B_AX_SIC_EN_FORCE_CLKREQ: u32 = 1 << 4;
    // R_AX_LBC_WATCHDOG
    pub const B_AX_LBC_TIMER: u32 = 0xf << 4;
    pub const B_AX_LBC_FLAG: u32 = 1 << 1;
    pub const B_AX_LBC_EN: u32 = 1 << 0;
    // R_AX_MDIO_CFG
    pub const B_AX_MDIO_PHY_ADDR_MASK: u16 = 0x3 << 12;
    pub const B_AX_MDIO_RFLAG: u16 = 1 << 9;
    pub const B_AX_MDIO_WFLAG: u16 = 1 << 8;
    pub const B_AX_MDIO_ADDR_MASK: u16 = 0x1f;
    // R_AX_HAXI_INIT_CFG1 (RTL8852C)
    pub const B_AX_STOP_AXI_MST: u32 = 1 << 17;
    pub const B_AX_RXBD_MODE_V1: u32 = 1 << 14;
    pub const B_AX_HAXI_MAX_RXDMA_MASK: u32 = 0x3 << 8;
    pub const B_AX_RXHCI_EN_V1: u32 = 1 << 15;
    pub const B_AX_TXHCI_EN_V1: u32 = 1 << 7;
    pub const B_AX_HAXI_MAX_TXDMA_MASK: u32 = 0x3;
    pub const B_AX_WD_ITVL_IDLE_V1_MASK: u32 = 0xf << 28;
    pub const B_AX_WD_ITVL_ACT_V1_MASK: u32 = 0xf << 24;
    pub const B_AX_MAX_TAG_NUM_V1_MASK: u32 = 0x7;

    // R_AX_H2CREG_CTRL / R_AX_C2HREG_CTRL
    pub const B_AX_H2CREG_TRIGGER: u32 = 1 << 0;
    pub const B_AX_C2HREG_TRIGGER: u32 = 1 << 0;
    // R_AX_DMAC_FUNC_EN
    pub const B_AX_MAC_FUNC_EN: u32 = 1 << 30;
    pub const B_AX_DMAC_FUNC_EN: u32 = 1 << 29;
    pub const B_AX_MPDU_PROC_EN: u32 = 1 << 28;
    pub const B_AX_WD_RLS_EN: u32 = 1 << 27;
    pub const B_AX_DLE_WDE_EN: u32 = 1 << 26;
    pub const B_AX_TXPKT_CTRL_EN: u32 = 1 << 25;
    pub const B_AX_STA_SCH_EN: u32 = 1 << 24;
    pub const B_AX_DLE_PLE_EN: u32 = 1 << 23;
    pub const B_AX_PKT_BUF_EN: u32 = 1 << 22;
    pub const B_AX_DMAC_TBL_EN: u32 = 1 << 21;
    pub const B_AX_PKT_IN_EN: u32 = 1 << 20;
    pub const B_AX_DLE_CPUIO_EN: u32 = 1 << 19;
    pub const B_AX_DISPATCHER_EN: u32 = 1 << 18;
    pub const B_AX_BBRPT_EN: u32 = 1 << 17;
    pub const B_AX_MAC_SEC_EN: u32 = 1 << 16;
    pub const B_AX_DMACREG_GCKEN: u32 = 1 << 15;
    pub const B_AX_H_AXIDMA_EN: u32 = 1 << 14;
    // R_AX_DMAC_CLK_EN
    pub const B_AX_DLE_WDE_CLK_EN: u32 = 1 << 26;
    pub const B_AX_DLE_PLE_CLK_EN: u32 = 1 << 23;
    pub const B_AX_DISPATCHER_CLK_EN: u32 = 1 << 18;
    pub const B_AX_AXIDMA_CLK_EN: u32 = 1 << 9;
    // R_AX_LTR_CTRL_0 / _1
    pub const B_AX_LTR_WD_NOEMP_CHK: u32 = 1 << 6;
    pub const B_AX_APP_LTR_ACT: u32 = 1 << 5;
    pub const B_AX_APP_LTR_IDLE: u32 = 1 << 4;
    pub const B_AX_LTR_EN: u32 = 1 << 1;
    pub const B_AX_LTR_HW_EN: u32 = 1 << 0;
    pub const B_AX_LTR_SPACE_IDX_MASK: u32 = 0x3 << 12;
    pub const B_AX_LTR_IDLE_TIMER_IDX_MASK: u32 = 0x7 << 8;
    pub const B_AX_LTR_RX0_TH_MASK: u32 = 0xfff;
    pub const B_AX_LTR_RX1_TH_MASK: u32 = 0xfff << 16;
    pub const PCI_LTR_SPC_500US: u32 = 2;
    pub const PCI_LTR_IDLE_TIMER_3_2MS: u32 = 7;
    // R_AX_TX_ADDRESS_INFO_MODE_SETTING / R_AX_PKTIN_SETTING
    pub const B_AX_HOST_ADDR_INFO_8B_SEL: u32 = 1 << 0;
    pub const B_AX_WD_ADDR_INFO_LENGTH: u32 = 1 << 1;
    // R_AX_HCI_FC_CTRL
    pub const B_AX_HCI_FC_CH12_FULL_COND_MASK: u32 = 0x3 << 10;
    pub const B_AX_HCI_FC_CH12_EN: u32 = 1 << 3;
    pub const B_AX_HCI_FC_EN: u32 = 1 << 0;
    // R_AX_CH_PAGE_CTRL
    pub const B_AX_PREC_PAGE_CH12_MASK: u32 = 0x1ff << 16;
    // R_AX_WDE_PKTBUF_CFG / R_AX_PLE_PKTBUF_CFG
    pub const B_AX_FREE_PAGE_NUM_MASK: u32 = 0x1fff << 16;
    pub const B_AX_START_BOUND_MASK: u32 = 0x3f << 8;
    pub const B_AX_PAGE_SEL_MASK: u32 = 0x3;
    pub const S_AX_PAGE_SEL_64: u32 = 0;
    pub const S_AX_PAGE_SEL_128: u32 = 1;
    pub const S_AX_PAGE_SEL_256: u32 = 2;
    /// `DLE_BOUND_UNIT`.
    pub const DLE_BOUND_UNIT: u32 = 8 * 1024;
    // R_AX_*_QTA*_CFG
    pub const B_AX_QTA_MAX_SIZE_MASK: u32 = 0xfff << 16;
    pub const B_AX_QTA_MIN_SIZE_MASK: u32 = 0xfff;
    // R_AX_WDE_INI_STATUS / R_AX_PLE_INI_STATUS
    /// `WDE_MGN_INI_RDY` / `PLE_MGN_INI_RDY`: queue and buffer managers ready.
    pub const MGN_INI_RDY: u32 = 0x3;
    // R_AX_CMAC_FUNC_EN
    pub const B_AX_CMAC_EN: u32 = 1 << 30;
    pub const B_AX_CMAC_TXEN: u32 = 1 << 29;
    pub const B_AX_CMAC_RXEN: u32 = 1 << 28;
    pub const B_AX_FORCE_CMACREG_GCKEN: u32 = 1 << 15;
    pub const B_AX_PHYINTF_EN: u32 = 1 << 5;
    pub const B_AX_CMAC_DMA_EN: u32 = 1 << 4;
    pub const B_AX_PTCLTOP_EN: u32 = 1 << 3;
    pub const B_AX_SCHEDULER_EN: u32 = 1 << 2;
    pub const B_AX_TMAC_EN: u32 = 1 << 1;
    pub const B_AX_RMAC_EN: u32 = 1 << 0;

    // R_AX_SYS_PW_CTRL (power off)
    pub const B_AX_SOP_ASWRM: u32 = 1 << 31;
    pub const B_AX_SOP_PWMM_DSWR: u32 = 1 << 29;
    // R_AX_WLLPS_CTRL
    pub const B_AX_LPSOP_ASWRM: u32 = 1 << 17;
    pub const B_AX_LPSOP_DSWRM: u32 = 1 << 9;
    pub const SW_LPS_OPTION: u32 = 0x0001_a0b2;
    // R_AX_SYS_SWR_CTRL1
    pub const B_AX_SYM_CTRL_SPS_PWMFREQ: u32 = 1 << 10;
    // R_AX_SPS_DIG_ON_CTRL0
    pub const B_AX_REG_ZCDC_H_MASK: u32 = 0x3 << 17;
    // R_AX_SPSLDO_ON_CTRL1 / R_AX_SPSANA_ON_CTRL1
    pub const B_AX_FPWMDELAY: u32 = 1 << 3;
    // R_AX_WLAN_XTAL_SI_CONFIG
    pub const B_AX_XTAL_SI_ADDR_NOT_CHK: u32 = 1 << 0;
    // R_AX_GPIO0_16_EECS_EESK_LED1_PULL_LOW_EN
    pub const B_AX_GPIO10_PULL_LOW_EN: u32 = 1 << 10;
    pub const B_AX_GPIO16_PULL_LOW_EN_V1: u32 = 1 << 19;
    // R_AX_WLRF_CTRL
    pub const B_AX_AFC_AFEDIG: u32 = 1 << 17;
    pub const B_AX_WLRF1_CTRL_7: u32 = 1 << 15;
    pub const B_AX_WLRF1_CTRL_1: u32 = 1 << 9;
    pub const B_AX_WLRF_CTRL_7: u32 = 1 << 7;
    pub const B_AX_WLRF_CTRL_1: u32 = 1 << 1;
    // R_AX_PHYREG_SET
    pub const PHYREG_SET_ALL_CYCLE: u8 = 0x8;
    // R_AX_IC_PWR_STATE
    pub const B_AX_WLMAC_PWR_STE_MASK: u32 = 0x3 << 8;
    pub const MAC_AX_MAC_OFF: u32 = 0;
    pub const MAC_AX_MAC_ON: u32 = 1;
    pub const MAC_AX_MAC_LPS: u32 = 2;
    // R_AX_PLATFORM_ENABLE
    pub const B_AX_APB_WRAP_EN: u32 = 1 << 2;
    // R_AX_HCI_FUNC_EN
    pub const B_AX_HCI_RXDMA_EN: u32 = 1 << 1;
    pub const B_AX_HCI_TXDMA_EN: u32 = 1 << 0;
    /// `CPU_LOCAL_BASE_ADDR`: the WCPU local block behind the indirect window.
    pub const CPU_LOCAL_BASE_ADDR: u32 = 0x1800_3000;
    /// `R_AX_WDT_CTRL` (CPU local).
    pub const R_AX_WDT_CTRL: u32 = 0x0040;
    /// `R_AX_WDT_STATUS` (CPU local).
    pub const R_AX_WDT_STATUS: u32 = 0x0044;
    pub const WDT_CTRL_ALL_DIS: u32 = 0;
    pub const B_AX_FS_WDT_INT: u32 = 1 << 8;
    pub const B_AX_FS_WDT_INT_MSK: u32 = 1 << 0;

    // RTL8922A (BE) interrupt bits
    pub const B_BE_HCI_AXIDMA_INT_EN0: u32 = 1 << 5;
    pub const B_BE_HS0_IND_INT_EN0: u32 = 1 << 0;
    pub const B_BE_HALT_C2H_INT_EN: u32 = 1 << 21;
    pub const B_BE_WDT_TIMEOUT_INT_EN: u32 = 1 << 22;
    pub const B_BE_RDU_CH1_INT_IMR_V1: u32 = 1 << 26;
    pub const B_BE_RDU_CH0_INT_IMR_V1: u32 = 1 << 25;
    pub const B_BE_PCIE_RX_RX0P2_IMR0_V1: u32 = 1 << 16;
    pub const B_BE_PCIE_RX_RPQ0_IMR0_V1: u32 = 1 << 17;

    // RTL8852C power (`rtw8852c_pwr_on_func()`)
    // R_AX_SYS_STATUS1
    pub const B_AX_PAD_HCI_SEL_V2_MASK: u32 = 0x7 << 3;
    pub const MAC_AX_HCI_SEL_PCIE_USB: u32 = 3;
    // R_AX_LDO_AON_CTRL0
    pub const B_AX_PD_REGU_L: u32 = 1 << 16;
    // R_AX_SPS_DIG_ON_CTRL0
    pub const B_AX_OCP_L1_MASK: u32 = 0x7 << 13;
    // R_AX_SYS_ISO_CTRL_EXTEND
    pub const B_AX_CMAC1_FEN: u32 = 1 << 30;
    pub const B_AX_R_SYM_FEN_WLBBGLB_1: u32 = 1 << 17;
    pub const B_AX_R_SYM_FEN_WLBBFUN_1: u32 = 1 << 16;
    pub const B_AX_R_SYM_ISO_CMAC12PP: u32 = 1 << 5;
    // R_AX_AFE_CTRL1: B_AX_R_SYM_WLCMAC1_P4_PC_EN .. B_AX_R_SYM_WLCMAC1_PC_EN
    pub const B_AX_R_SYM_WLCMAC1_ALL_PC_EN: u32 = 0x1f;
    // R_AX_GPIO0_15_EECS_EESK_LED1_PULL_LOW_EN (same address as GPIO0_16)
    pub const B_AX_LED1_PULL_LOW_EN: u32 = 1 << 18;
    pub const B_AX_EESK_PULL_LOW_EN: u32 = 1 << 17;
    pub const B_AX_EECS_PULL_LOW_EN: u32 = 1 << 16;
    // R_AX_DMAC_FUNC_EN (RTL8852C name of bit 15)
    pub const B_AX_MAC_UN_EN: u32 = 1 << 15;
    // R_AX_LED1_FUNC_SEL
    pub const B_AX_PINMUX_EESK_FUNC_SEL_V1_MASK: u32 = 0xf << 24;
    // R_AX_SYS_PW_CTRL
    pub const B_AX_XTAL_OFF_A_DIE: u32 = 1 << 22;
    // R_AX_HAXI_INIT_CFG1 (RTL8852C)
    pub const B_AX_DMA_MODE_MASK: u32 = 0x3 << 18;
    pub const DMA_MOD_PCIE_1B: u32 = 0x0;
    // R_AX_HAXI_DMA_STOP2: B_AX_STOP_CH10 | B_AX_STOP_CH11
    pub const B_AX_STOP_CH10_11: u32 = 0x3;
    // R_AX_AFE_OFF_CTRL1
    pub const B_AX_S1_LDO_VSEL_F_MASK: u32 = 0x3 << 24;
    pub const B_AX_S0_LDO_VSEL_F_MASK: u32 = 0x3 << 21;

    // RTL8922A (BE) power, MAC and PCIe (`reg.h`, `pci.h`)
    // R_SYS_PW_CTRL as BE spells it (same bits as B_AX_*)
    pub const B_BE_XTAL_OFF_A_DIE: u32 = 1 << 22;
    pub const B_BE_PSUS_OFF_CAPC_EN: u32 = 1 << 14;
    // R_BE_SYS_PAGE_CLK_GATED
    pub const B_BE_CPHY_POWER_READY_CHK: u32 = 1 << 24;
    pub const B_BE_PCIE_PRST_DEBUNC_PERIOD_MASK: u32 = 0x3 << 22;
    pub const B_BE_SYM_PRST_DEBUNC_SEL: u32 = 1 << 21;
    pub const B_BE_CPHY_AUXCLK_OP: u32 = 1 << 20;
    pub const B_BE_SOP_OFFPOOBS_PC: u32 = 1 << 18;
    // R_BE_ANAPAR_POW_MAC
    pub const B_BE_POW_PC_LDO_PORT1: u8 = 1 << 3;
    pub const B_BE_POW_PC_LDO_PORT0: u8 = 1 << 2;
    // R_BE_SYS_ADIE_PAD_PWR_CTRL
    pub const B_BE_SYM_PADPDN_WL_RFC1_1P3: u32 = 1 << 6;
    pub const B_BE_SYM_PADPDN_WL_RFC0_1P3: u32 = 1 << 5;
    // R_BE_GPIO_MUXCFG
    pub const B_BE_BOOT_MODE: u32 = 1 << 19;
    // R_BE_SYS_SDIO_CTRL
    pub const B_BE_PCIE_DIS_L2__CTRL_LDO_HCI: u32 = 1 << 15;
    pub const B_BE_PCIE_DIS_L2_RTK_PERST: u32 = 1 << 14;
    pub const B_BE_PCIE_FORCE_IBX_EN: u32 = 1 << 12;
    // R_BE_HCI_OPT_CTRL
    pub const B_BE_HCI_WLAN_IO_ST: u32 = 1 << 31;
    pub const B_BE_HCI_WLAN_IO_EN: u32 = 1 << 28;
    pub const B_BE_HAXIDMA_IO_ST: u32 = 1 << 27;
    pub const B_BE_HAXIDMA_BACKUP_RESTORE_ST: u32 = 1 << 26;
    pub const B_BE_HAXIDMA_IO_EN: u32 = 1 << 24;
    pub const BIT_WAKE_CTRL_V1: u32 = 1 << 23;
    // R_BE_FEN_RST_ENABLE
    pub const B_BE_R_SYM_ISO_ADDA_P12PP: u32 = 1 << 21;
    pub const B_BE_R_SYM_ISO_ADDA_P02PP: u32 = 1 << 20;
    pub const B_BE_FEN_BB_IP_RSTN: u32 = 1 << 1;
    pub const B_BE_FEN_BBPLAT_RSTB: u32 = 1 << 0;
    // R_BE_PLATFORM_ENABLE
    pub const B_BE_HOLD_AFTER_RESET: u32 = 1 << 11;
    // R_BE_WLLPS_CTRL
    pub const B_BE_FORCE_LEAVE_LPS: u32 = 1 << 3;
    /// `rtw8922a_pwr_off_func()`'s `R_BE_WLLPS_CTRL` value.
    pub const BE_SW_LPS_OPTION: u32 = 0x0000_a1b2;
    // R_BE_WLRESUME_CTRL
    pub const B_BE_LPSROP_CMAC1: u32 = 1 << 13;
    pub const B_BE_LPSROP_CMAC0: u32 = 1 << 12;
    // R_BE_SYSON_FSM_MON
    pub const WLAN_FSM_MASK: u32 = 0x00ff_ffff;
    pub const WLAN_FSM_SET: u32 = 0x0400_0000;
    pub const WLAN_FSM_STATE_MASK: u32 = 0x1ff;
    pub const WLAN_FSM_IDLE: u32 = 0;
    // R_BE_EFUSE_CTRL_2_V1
    pub const B_BE_R_SYM_AUTOLOAD_WITH_PMC_SEL: u32 = 1 << 24;
    // R_BE_SYS_CFG5
    pub const B_BE_WDT_WAKE_PCIE_EN: u32 = 1 << 10;
    pub const B_BE_WDT_WAKE_USB_EN: u32 = 1 << 9;
    // R_BE_HISR0
    pub const B_BE_HALT_C2H_INT: u32 = 1 << 21;
    // R_BE_WCPU_FW_CTRL (same address as R_AX_WCPU_FW_CTRL, different bits)
    pub const B_BE_RUN_ENV_MASK: u32 = 0x3 << 30;
    pub const B_BE_WCPU_FWDL_STATUS_SHIFT: u32 = 26;
    pub const B_BE_WCPU_FWDL_STATUS_MASK: u32 = 0xf << 26;
    pub const B_BE_WDT_PLT_RST_EN: u32 = 1 << 17;
    pub const B_BE_HOST_EXIST: u32 = 1 << 16;
    pub const B_BE_BBMCU0_FWDL_EN: u32 = 1 << 11;
    pub const B_BE_DATACPU_FWDL_EN: u32 = 1 << 10;
    pub const B_BE_WLANCPU_FWDL_EN: u32 = 1 << 9;
    pub const B_BE_WCPU_ROM_CUT_GET: u32 = 1 << 8;
    pub const B_BE_WCPU_ROM_CUT_VAL_MASK: u32 = 0xf << 4;
    pub const B_BE_H2C_PATH_RDY: u32 = 1 << 1;
    pub const B_BE_DLFW_PATH_RDY: u32 = 1 << 0;
    // R_BE_FW_AUTO_CAL_DELAY
    pub const B_BE_WCPU_FW_DELAY_COUNT_VALID: u32 = 1 << 15;
    pub const B_BE_WCPU_FW_DELAY_COUNT_MASK: u32 = 0x7fff;
    /// `rtw89_fw_download_suit()`'s RTL8922A `R_BE_SECURE_BOOT_MALLOC_INFO`.
    pub const BE_SECURE_BOOT_MALLOC_8922A: u32 = 0x2024_8000;
    // R_BE_DCPU_PLATFORM_ENABLE
    pub const B_BE_DCPU_PLATFORM_EN: u32 = 1 << 0;
    // R_BE_AFE_ON_CTRL1
    pub const B_BE_REG_CK_MON_CK960M_EN: u32 = 1 << 28;
    // R_BE_DMAC_FUNC_EN (BE-only bits; the rest are B_AX_*'s positions)
    pub const B_BE_H_AXIDMA_EN: u32 = 1 << 14;
    pub const B_BE_DMAC_MLO_EN: u32 = 1 << 11;
    pub const B_BE_PLRLS_EN: u32 = 1 << 10;
    pub const B_BE_P_AXIDMA_EN: u32 = 1 << 9;
    pub const B_BE_DLE_DATACPUIO_EN: u32 = 1 << 8;
    pub const B_BE_LTR_CTL_EN: u32 = 1 << 7;
    // R_BE_DMAC_TABLE_CTRL
    pub const B_BE_DMAC_ADDR_MODE: u32 = 1 << 12;
    // R_BE_CMAC_SHARE_FUNC_EN
    pub const B_BE_CMAC_SHARE_EN: u32 = 1 << 30;
    pub const B_BE_RESPBA_EN: u32 = 1 << 2;
    pub const B_BE_ADDRSRCH_EN: u32 = 1 << 1;
    pub const B_BE_BTCOEX_EN: u32 = 1 << 0;
    // R_BE_CMAC_FUNC_EN (BE-only bits)
    pub const B_BE_TXTIME_EN: u32 = 1 << 8;
    pub const B_BE_RESP_PKTCTL_EN: u32 = 1 << 7;
    pub const B_BE_SIGB_EN: u32 = 1 << 6;
    // R_BE_WDE_PKTBUF_CFG / R_BE_PLE_PKTBUF_CFG
    pub const B_BE_FREE_PAGE_NUM_MASK: u32 = 0x1fff << 16;
    pub const B_BE_START_BOUND_MASK: u32 = 0x7f << 8;
    // R_BE_CH_PAGE_CTRL
    pub const B_BE_PREC_PAGE_CH12_V1_MASK: u32 = 0x3f << 16;
    // R_BE_HAXI_INIT_CFG1
    pub const B_BE_CFG_WD_PERIOD_IDLE_MASK: u32 = 0xf << 28;
    pub const B_BE_CFG_WD_PERIOD_ACTIVE_MASK: u32 = 0xf << 24;
    pub const B_BE_SET_BDRAM_BOUND: u32 = 1 << 16;
    pub const B_BE_RXQ_RXBD_MODE_MASK: u32 = 0x3 << 11;
    pub const B_BE_DMA_MODE_MASK: u32 = 0x7 << 8;
    pub const S_BE_DMA_MOD_PCIE_NO_DATA_CPU: u32 = 0x0;
    pub const B_BE_STOP_AXI_MST: u32 = 1 << 7;
    pub const B_BE_RXDMA_EN: u32 = 1 << 5;
    pub const B_BE_TXDMA_EN: u32 = 1 << 4;
    pub const B_BE_MAX_RXDMA_MASK: u32 = 0x3 << 2;
    pub const B_BE_MAX_TXDMA_MASK: u32 = 0x3;
    /// `PCIE_RXBD_NORM` (`MAC_AX_RXBD_PKT`).
    pub const PCIE_RXBD_NORM: u32 = 0;
    // R_BE_HAXI_DMA_STOP1
    pub const B_BE_STOP_WPDMA: u32 = 1 << 31;
    pub const B_BE_STOP_CH14: u32 = 1 << 14;
    pub const B_BE_STOP_CH13: u32 = 1 << 13;
    pub const B_BE_STOP_CH12: u32 = 1 << 12;
    /// `B_BE_STOP_CH0` .. `B_BE_STOP_CH11`.
    pub const B_BE_STOP_CH0_11: u32 = 0xfff;
    /// `B_BE_TX_STOP1_MASK`: `B_BE_STOP_CH0` .. `B_BE_STOP_CH14`.
    pub const B_BE_TX_STOP1_MASK: u32 = 0x7fff;
    // R_BE_HAXI_DMA_BUSY1
    pub const B_BE_HAXI_MST_BUSY: u32 = 1 << 31;
    pub const B_BE_RPQ0_BUSY_V1: u32 = 1 << 17;
    pub const B_BE_RXQ0_BUSY_V1: u32 = 1 << 16;
    /// `DMA_BUSY1_CHECK_BE`: `B_BE_CH0_BUSY` .. `B_BE_CH14_BUSY`.
    pub const DMA_BUSY1_CHECK_BE: u32 = 0x7fff;
    // R_BE_TXBD_RWPTR_CLR1 / R_BE_RXBD_RWPTR_CLR1_V1
    /// `B_BE_CLR_ALL_IDX_MASK`: `B_BE_CLR_CH0_IDX` .. `B_BE_CLR_CH14_IDX`.
    pub const B_BE_CLR_ALL_IDX_MASK: u32 = 0x7fff;
    pub const B_BE_CLR_RPQ0_IDX: u32 = 1 << 1;
    pub const B_BE_CLR_RXQ0_IDX: u32 = 1 << 0;
    // R_BE_HAXI_EXP_CTRL_V1
    pub const B_BE_MAX_TAG_NUM_MASK: u32 = 0xf;
    // R_BE_HAXI_MST_WDT_TIMEOUT_SEL_V1
    pub const B_BE_HAXI_MST_WDT_TIMEOUT_SEL_MASK: u32 = 0x1f;
    // R_BE_PCIE_FRZ_CLK / R_BE_PCIE_PS_CTRL / R_BE_PCIE_LAT_CTRL
    pub const B_BE_PCIE_EN_AUX_CLK: u32 = 1 << 0;
    pub const B_BE_CMAC_EXIT_L1_EN: u32 = 1 << 7;
    pub const B_BE_SYM_AUX_CLK_SEL: u32 = 1 << 15;
    // R_BE_L1_2_CTRL_HCILDO
    pub const B_BE_PCIE_DIS_L1_2_CTRL_HCILDO: u32 = 1 << 0;
    // R_BE_SER_PL1_CTRL / R_BE_REG_PL1_MASK
    pub const B_BE_PL1_SER_PL1_EN: u32 = 1 << 31;
    pub const B_BE_PL1_TIMER_UNIT_MASK: u32 = 0x7 << 17;
    pub const PCIE_SER_TIMER_UNIT: u32 = 0x2;
    pub const B_BE_SER_PCLKREQ_ACK_MASK: u32 = 1 << 5;
    pub const B_BE_SER_PM_CLK_MASK: u32 = 1 << 4;
    pub const B_BE_SER_LTSSM_IMR: u32 = 1 << 3;
    pub const B_BE_SER_PM_MASTER_IMR: u32 = 1 << 2;
    pub const B_BE_SER_L1SUB_IMR: u32 = 1 << 1;
    pub const B_BE_SER_PMU_IMR: u32 = 1 << 0;
    // R_BE_LTR_*
    pub const B_BE_LTR_HW_EN: u32 = 1 << 0;
    pub const B_BE_LTR_IDLE_TIMER_IDX_MASK: u32 = 0x7 << 8;
    pub const B_BE_LTR_IDX_IDLE_MASK: u32 = 0x3 << 14;
    pub const B_BE_LTR_IDX_ACTIVE_MASK: u32 = 0x3 << 12;
    pub const B_BE_LTR_CMAC1_RX_USE_PG_TH_MASK: u32 = 0xfff << 16;
    pub const B_BE_LTR_CMAC0_RX_USE_PG_TH_MASK: u32 = 0xfff;
    pub const B_BE_ENABLE_LTR_CTL_DECISION: u32 = 1 << 31;
    pub const B_BE_LTR_IDX_DISABLE_V1_MASK: u32 = 0x3 << 8;
    pub const B_BE_LTR_EN_PORT_V1_MASK: u32 = 0x7 << 4;
    pub const B_BE_LTR_HW_DEC_EN_V1: u32 = 1 << 4;
    pub const B_BE_LTR_SPACE_IDX_MASK: u32 = 0x3;
    // R_BE_PCIE_MIT0_TMR / _CNT
    pub const B_BE_PCIE_MIT0_RX_TMR_MASK: u32 = 0x3 << 4;
    pub const BE_MIT0_TMR_UNIT_1MS: u32 = 0;
    pub const B_BE_PCIE_RX_MIT0_CNT_MASK: u32 = 0xff << 24;
    pub const B_BE_PCIE_RX_MIT0_TMR_CNT_MASK: u32 = 0xff << 8;
}
