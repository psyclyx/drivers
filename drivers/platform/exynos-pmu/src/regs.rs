//! Zuma Pro DT properties and exynos-pmu-if.c.
hw::regs! {
    /// PMU_ALIVE, Zuma Pro offsets.
    pub map PMU {
        /// SYSIP_DAT0 retained boot mode.
        SYSIP_DAT0: u32 = 0x0810, unordered;
        /// Local power inputs.
        PMU_CPU_IN: u32 = 0x1024, array(13, 0x80), unordered;
        /// Cluster zero watchdog counter gate in NONCPU_OUT.
        CL0_NONCPU_OUT: u32 = 0x1220, unordered;
        /// Cluster zero watchdog reset route in NONCPU_INT_EN.
        CL0_NONCPU_INT_EN: u32 = 0x1244, unordered;
        /// Cluster one watchdog counter gate in NONCPU_OUT.
        CL1_NONCPU_OUT: u32 = 0x1520, unordered;
        /// Cluster one watchdog reset route in NONCPU_INT_EN.
        CL1_NONCPU_INT_EN: u32 = 0x1544, unordered;
        /// Wake source enables.
        WAKEUP_INT_EN: u32 = 0x3944, array(2, 0x20), unordered;
        /// Latched wake status.
        WAKEUP_STAT: u32 = 0x3950, array(2, 0x20), unordered;
        /// External interrupt wake mask.
        EINT_WAKEUP_MASK: u32 = 0x3a80, array(3, 4), unordered;
        /// Watchdog reset causes by cluster.
        RST_STAT: u32 = 0x3b44, unordered;
        /// NFC oscillator pad.
        CLKOUT_PAD: u32 = 0x3e84, unordered;
        /// eUSB2.
        USB20_PHY_CONTROL: u32 = 0x3eb0, unordered;
        /// PIPE3 and DP.
        USB31_PHY_CONTROL: u32 = 0x3eb4, unordered;
        /// Display DSI.
        MIPI_PHY_CONTROL: u32 = 0x3eb8, unordered;
        /// Shared camera CSI.
        MIPI_CSI_PHY_CONTROL: u32 = 0x3ebc, unordered;
        /// UFS.
        UFS_PHY_CONTROL: u32 = 0x3ec0, unordered;
        /// PCI Express 0.
        PCIE0_PHY_CONTROL: u32 = 0x3ec4, unordered;
        /// PCI Express 1.
        PCIE1_PHY_CONTROL: u32 = 0x3ec8, unordered;
        /// PCI Express auxiliary PHY. Used when parking an unused lane.
        PCIE2_PHY_CONTROL: u32 = 0x3ecc, unordered;
    }
}

/// nWDTRESET, one permits the watchdog reset signal.
pub const NWDTRESET: u8 = 2;
/// CNT_EN_WDT.
pub const CNT_EN_WDT: u8 = 4;
