//! Samsung Exynos vendor registers. The standard UFSHCI block uses
//! [`crate::regs`]. The vendor apertures have independent origins.
//!
//! linux: `drivers/ufs/ufs-vs-regs.h`, `ufs-exynos.c` and the
//! UniPro 1.8 / 0x800-stride PMA layout in `zuma/ufs-cal.h`.
//! Analogue trims without a published name use the hex offset.

hw::regs! {
    /// HSI2 system controller. linux: ufs-exynos-crypto.c.
    pub map HSI2 {
        /// KDN control bits readable by the host.
        HSI2_KDN_CONTROL_MONITOR: u32 = 0x400, unordered;
    }
}

hw::regs! {
    /// Vendor HCI registers.
    pub map HCI {
        /// TX segment size and prefetch.
        HCI_TXPRDT_ENTRY_SIZE: u32 = 0x000, unordered;
        /// RX segment size.
        HCI_RXPRDT_ENTRY_SIZE: u32 = 0x004, unordered;
        /// UniPro ticks per microsecond.
        HCI_1US_TO_CNT_VAL: u32 = 0x00c, unordered;
        /// One bit per transfer slot. Set for a SCSI command.
        HCI_UTRL_NEXUS_TYPE: u32 = 0x040, unordered;
        /// One bit per task slot. Set for an individual task.
        HCI_UTMRL_NEXUS_TYPE: u32 = 0x044, unordered;
        /// Link and UniPro reset.
        HCI_SW_RST: u32 = 0x050, unordered;
        /// Command and DMA ordering.
        HCI_DATA_REORDER: u32 = 0x060, unordered;
        /// AXI burst size and WLU enable.
        HCI_AXIDMA_RWDATA_BURST_LEN: u32 = 0x06c, unordered;
        /// Active-low device reset output.
        HCI_GPIO_OUT: u32 = 0x070, unordered;
        /// Fatal data-link errors.
        HCI_ERROR_EN_DL_LAYER: u32 = 0x07c, unordered;
        /// Fatal network errors.
        HCI_ERROR_EN_N_LAYER: u32 = 0x080, unordered;
        /// Fatal transport errors.
        HCI_ERROR_EN_T_LAYER: u32 = 0x084, unordered;
        /// Interrupt aggregation time base.
        HCI_UFSHCI_V2P1_CTRL: u32 = 0x08c, unordered;
        /// Actual clock stops.
        HCI_CLKSTOP_CTRL: u32 = 0x0b0, unordered;
        /// Clock stop permissions.
        HCI_FORCE_HCS: u32 = 0x0b4, unordered;
        /// Disable UFS I/O processor clock gating.
        HCI_IOP_ACG_DISABLE: u32 = 0x100, unordered;
    }
}

hw::regs! {
    /// Direct UniPro and PCS aperture.
    pub map UNIPRO {
        /// PCS byte enables and lane selector.
        UNIP_COMP_AXI_AUX_FIELD: u32 = 0x0040, unordered;
        /// UniPro 1.8 clock period in sixteenths of a nanosecond.
        UNIP_COMP_CLK_PERIOD: u32 = 0x0044, unordered;
        /// TX MIB 0x04.
        PCS_TX_04: u32 = 0x2010, unordered;
        /// RX MIB 0x11.
        PCS_RX_11: u32 = 0x2044, unordered;
        /// RX MCLK period.
        PCS_RX_PERIOD: u32 = 0x2048, unordered;
        /// RX line-reset detection. Three bytes, MSB first.
        PCS_RX_LINE_RESET: u32 = 0x206c, array(3, 4), unordered;
        /// RX MIB 0x25.
        PCS_RX_25: u32 = 0x2094, unordered;
        /// RX MIB 0x2f.
        PCS_RX_2F: u32 = 0x20bc, unordered;
        /// TX MIB 0x7f.
        PCS_TX_7F: u32 = 0x21fc, unordered;
        /// RX MIB 0x84.
        PCS_RX_84: u32 = 0x2210, unordered;
        /// TX MIB 0xa9.
        PCS_TX_A9: u32 = 0x22a4, unordered;
        /// TX MCLK period.
        PCS_TX_PERIOD: u32 = 0x22a8, unordered;
        /// TX line reset. Three bytes, MSB first.
        PCS_TX_LINE_RESET: u32 = 0x22ac, array(3, 4), unordered;
        /// M-PHY common MIB 0x200.
        PCS_COMMON_200: u32 = 0x2800, unordered;
        /// Reference frequency selection.
        PCS_REF_CLOCK: u32 = 0x2808, unordered;
        /// Available TX lanes.
        UNIP_PA_AVAILTXDATALENS: u32 = 0x3080, unordered;
        /// Available RX lanes.
        UNIP_PA_AVAILRXDATALENS: u32 = 0x3100, unordered;
        /// Local TX line control.
        UNIP_PA_LOCAL_TX_LCC_ENABLE: u32 = 0x3178, unordered;
        /// Active TX lanes.
        UNIP_PA_ACTIVETXDATALENS: u32 = 0x3180, unordered;
        /// Connected TX lanes.
        UNIP_PA_CONNECTEDTXDATALANES: u32 = 0x3184, unordered;
        /// Active RX lanes.
        UNIP_PA_ACTIVERXDATALENS: u32 = 0x3200, unordered;
        /// Connected RX lanes.
        UNIP_PA_CONNECTEDRXDATALANES: u32 = 0x3204, unordered;
        /// Maximum RX HS gear.
        UNIP_PA_MAXRXHSGEAR: u32 = 0x321c, unordered;
        /// Time to save configuration.
        UNIP_PA_SAVECONFIGTIME: u32 = 0x3290, unordered;
        /// Hibern8 duration.
        UNIP_PA_HIBERN8TIME: u32 = 0x329c, unordered;
        /// Peer data-link timeouts.
        UNIP_PA_PWRMODEUSERDATA: u32 = 0x32c0, array(3, 4), unordered;
        /// Peer refresh adaptation length.
        UNIP_PA_PEERRXHSADAPTREFRESH: u32 = 0x3348, unordered;
        /// Peer initial adaptation length.
        UNIP_PA_PEERRXHSADAPTINITIAL: u32 = 0x334c, unordered;
        /// TX high-speed adaptation.
        UNIP_PA_TXHSADAPTTYPE: u32 = 0x3350, unordered;
        /// MIB debug access.
        UNIP_PA_DBG_MODE: u32 = 0x38a4, unordered;
        /// UniPro debug options 1.
        UNIP_PA_DBG_OPTION_SUITE_1: u32 = 0x39a8, unordered;
        /// UniPro debug options 2.
        UNIP_PA_DBG_OPTION_SUITE_2: u32 = 0x39b4, unordered;
        /// Local data-link timeouts.
        UNIP_DL_TIMEOUT: u32 = 0x4104, array(3, 4), unordered;
        /// Data-link error interrupt mask.
        UNIP_DL_ERROR_IRQ_MASK: u32 = 0x4844, unordered;
        /// Local device ID.
        UNIP_N_DEVICEID: u32 = 0x5000, unordered;
        /// Local device ID valid.
        UNIP_N_DEVICEID_VALID: u32 = 0x5004, unordered;
        /// CPort connection state.
        UNIP_T_CONNECTIONSTATE: u32 = 0x6080, unordered;
        /// Peer device ID.
        UNIP_T_PEERDEVICEID: u32 = 0x6084, unordered;
        /// Local timer shadows for a power change.
        UNIP_DME_PWR_REQ_LOCALL2TIMER: u32 = 0x7888, array(3, 4), unordered;
        /// Peer timer shadows for a power change.
        UNIP_DME_PWR_REQ_REMOTEL2TIMER: u32 = 0x78b8, array(3, 4), unordered;
    }
}

hw::regs! {
    /// Embedded PHY analogue registers.
    pub map PMA {
        /// Common power control.
        PMA_POWER: u32 = 0x000, unordered;
        /// Common analogue trim.
        PMA_COMN_014: u32 = 0x014, unordered;
        /// Common analogue trim.
        PMA_COMN_02C: u32 = 0x02c, unordered;
        /// Common analogue trim.
        PMA_COMN_030: u32 = 0x030, unordered;
        /// Common analogue trim.
        PMA_COMN_034: u32 = 0x034, unordered;
        /// Common analogue trim.
        PMA_COMN_03C: u32 = 0x03c, unordered;
        /// Common analogue trim.
        PMA_COMN_058: u32 = 0x058, unordered;
        /// Common analogue trim.
        PMA_COMN_064: u32 = 0x064, unordered;
        /// Calibration state machine.
        PMA_CAL_CTRL: u32 = 0x140, unordered;
        /// Common analogue trim.
        PMA_COMN_150: u32 = 0x150, unordered;
        /// Common analogue trim.
        PMA_COMN_19C: u32 = 0x19c, unordered;
        /// Common analogue trim.
        PMA_COMN_1A0: u32 = 0x1a0, unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_804: u32 = 0x804, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_808: u32 = 0x808, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_80C: u32 = 0x80c, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_810: u32 = 0x810, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_814: u32 = 0x814, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_81C: u32 = 0x81c, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_8D0: u32 = 0x8d0, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_8E4: u32 = 0x8e4, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_8F4: u32 = 0x8f4, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_934: u32 = 0x934, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_938: u32 = 0x938, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_93C: u32 = 0x93c, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_964: u32 = 0x964, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_980: u32 = 0x980, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_998: u32 = 0x998, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_9CC: u32 = 0x9cc, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_9D0: u32 = 0x9d0, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_9F0: u32 = 0x9f0, array(2, 0x800), unordered;
        /// RX squelch.
        PMA_RX_SQUELCH: u32 = 0x9f4, array(2, 0x800), unordered;
        /// Receiver power control.
        PMA_RX_POWER: u32 = 0xa00, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_A20: u32 = 0xa20, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_A24: u32 = 0xa24, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_AAC: u32 = 0xaac, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_AB0: u32 = 0xab0, array(2, 0x800), unordered;
        /// Transceiver power control.
        PMA_TRSV_POWER: u32 = 0xb64, array(2, 0x800), unordered;
        /// Per-lane analogue trim.
        PMA_TRSV_BB0: u32 = 0xbb0, array(2, 0x800), unordered;
        /// Lane calibration complete.
        PMA_CAL_DONE: u32 = 0xc74, array(2, 0x800), unordered;
    }
}

/// HCI_FORCE_HCS permits REFCLKOUT, PMA, UFSP, REFCLK and UniPro stops.
pub const CLK_STOP_CTRL_EN_ALL: u32 = 0xde0;
/// Permission to stop the host core clock.
pub const HCI_CORECLK_STOP_EN: u32 = 1 << 4;
/// Permission to stop the UniPro MCLK.
pub const UNIPRO_MCLK_STOP_EN: u32 = 1 << 5;
/// Permission to stop the PMA interface.
pub const MPHY_APBCLK_STOP_EN: u32 = 1 << 10;
/// Keep the PMA interface accessible during a manual clock stop.
pub const CLK_STOP_ALL: u32 = 0x17;
/// Distance between PMA transceiver banks.
pub const PHY_PMA_LANE_OFFSET: usize = 0x800;
