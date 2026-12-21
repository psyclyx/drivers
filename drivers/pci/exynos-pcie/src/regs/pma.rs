//! Exynos PCIe PMA registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe PMA registers.
    pub map PMA {
        /// Shared PMA calibration.
        COMMON_0: u32 = 0x000, unordered;
        /// Global PHY power overrides.
        PHY_POWER: u32 = 0x00c, unordered;
        /// Shared PMA calibration.
        COMMON_18: u32 = 0x018, unordered;
        /// Shared PMA calibration.
        COMMON_1C: u32 = 0x01c, unordered;
        /// L1 exit PLL correction.
        PLL_EXIT: u32 = 0x02c, unordered;
        /// Shared PMA calibration.
        COMMON_40: u32 = 0x040, unordered;
        /// Shared PMA calibration.
        COMMON_1F4: u32 = 0x1f4, unordered;
        /// PHY reference clock power policy.
        REFCLK: u32 = 0x204, unordered;
        /// Per-lane power overrides.
        LANE_POWER: u32 = 0x208, array(2, 32), unordered;
        /// PLL power monitor.
        PLL: Power = 0x260, unordered;
        /// Shared PMA calibration.
        COMMON_2D4: u32 = 0x2d4, unordered;
        /// Force PHY input clock ungated.
        INPUT: u32 = 0x32c, unordered;
        /// Shared PMA calibration.
        COMMON_344: u32 = 0x344, unordered;
        /// Shared PMA calibration.
        COMMON_358: u32 = 0x358, unordered;
        /// Shared PMA calibration.
        COMMON_510: u32 = 0x510, unordered;
        /// Shared PMA calibration.
        COMMON_514: u32 = 0x514, unordered;
        /// Shared PMA calibration.
        COMMON_51C: u32 = 0x51c, unordered;
        /// Analog power control.
        ANALOG_POWER: u32 = 0x580, unordered;
        /// Shared PMA calibration.
        COMMON_590: u32 = 0x590, unordered;
        /// PLL override during power down.
        OVERRIDE: u32 = 0x600, unordered;
        /// Shared PMA calibration.
        COMMON_608: u32 = 0x608, unordered;
        /// Shared PMA calibration.
        COMMON_60C: u32 = 0x60c, unordered;
        /// Shared PMA calibration.
        COMMON_610: u32 = 0x610, unordered;
        /// Shared PMA calibration.
        COMMON_614: u32 = 0x614, unordered;
        /// Shared PMA calibration.
        COMMON_618: u32 = 0x618, unordered;
        /// Shared PMA calibration.
        COMMON_624: u32 = 0x624, unordered;
        /// Shared PMA calibration.
        COMMON_62C: u32 = 0x62c, unordered;
        /// Shared PMA calibration.
        COMMON_630: u32 = 0x630, unordered;
        /// Shared PMA calibration.
        COMMON_644: u32 = 0x644, unordered;
        /// Shared PMA calibration.
        COMMON_688: u32 = 0x688, unordered;
        /// Shared PMA calibration.
        COMMON_6D0: u32 = 0x6d0, unordered;
        /// Shared PMA calibration.
        COMMON_6D4: u32 = 0x6d4, unordered;
        /// Shared PMA calibration.
        COMMON_730: u32 = 0x730, unordered;
        /// Shared PMA calibration.
        COMMON_788: u32 = 0x788, unordered;
        /// Shared PMA calibration.
        COMMON_78C: u32 = 0x78c, unordered;
        /// Shared PMA calibration.
        COMMON_790: u32 = 0x790, unordered;
        /// Shared PMA calibration.
        COMMON_794: u32 = 0x794, unordered;
        /// Shared PMA calibration.
        COMMON_7F8: u32 = 0x7f8, unordered;
        /// Timing gates for low power.
        POWER_TIMER: u32 = 0x928, unordered;
        /// Shared PMA calibration.
        COMMON_944: u32 = 0x944, unordered;
        /// Shared PMA calibration.
        COMMON_948: u32 = 0x948, unordered;
        /// Shared PMA calibration.
        COMMON_94C: u32 = 0x94c, unordered;
        /// Shared PMA calibration.
        COMMON_950: u32 = 0x950, unordered;
        /// PLL lock.
        LOCK: Clock = 0xa80, array(2, 4096), unordered;
        /// Lane TX power mask 0.
        TX_POWER0: u32 = 0x1044, array(2, 4096), unordered;
        /// Lane TX power mask 1.
        TX_POWER1: u32 = 0x1048, array(2, 4096), unordered;
        /// Lane TX power mask 2.
        TX_POWER2: u32 = 0x104c, array(2, 4096), unordered;
        /// FOM and lane power control.
        RX_ENABLE: u32 = 0x1050, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1140: u32 = 0x1140, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1144: u32 = 0x1144, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1148: u32 = 0x1148, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_114C: u32 = 0x114c, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1150: u32 = 0x1150, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1154: u32 = 0x1154, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1158: u32 = 0x1158, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_115C: u32 = 0x115c, array(2, 4096), unordered;
        /// Receiver coefficient selection.
        COEFFICIENT: u32 = 0x119c, array(2, 4096), unordered;
        /// Adaptation hold control.
        HOLD: u32 = 0x11a0, array(2, 4096), unordered;
        /// Eye monitor settling time.
        SETTLE: u32 = 0x12a8, array(2, 4096), unordered;
        /// Eye monitor width.
        BIT_WIDTH: u32 = 0x12ac, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_12CC: u32 = 0x12cc, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_12DC: u32 = 0x12dc, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_130C: u32 = 0x130c, array(2, 4096), unordered;
        /// RX L1 exit correction.
        RX_EXIT: u32 = 0x1340, array(2, 4096), unordered;
        /// RX adjustment enable.
        RX_ADJUST: u32 = 0x1350, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_13B4: u32 = 0x13b4, array(2, 4096), unordered;
        /// Offset calibration and eye monitor completion.
        DONE: u32 = 0x140c, array(2, 4096), unordered;
        /// Eye monitor operating mode.
        MODE: u32 = 0x1548, array(2, 4096), unordered;
        /// Eye monitor sample count.
        SAMPLES: u32 = 0x154c, array(2, 4096), unordered;
        /// Receiver reference voltage.
        VREF: u32 = 0x1550, array(2, 4096), unordered;
        /// Receiver sampling phase.
        PHASE: u32 = 0x1558, array(2, 4096), unordered;
        /// Eye monitor bit errors, low bits.
        ERROR_LOW: u32 = 0x1560, array(2, 4096), unordered;
        /// Eye monitor bit errors, high bits.
        ERROR_HIGH: u32 = 0x1564, array(2, 4096), unordered;
        /// Clock and data recovery lock.
        CDR: u32 = 0x15c0, array(2, 4096), unordered;
        /// Transmitter pre-cursor.
        PRE: u32 = 0x1808, array(2, 4096), unordered;
        /// Transmitter post-cursor.
        POST: u32 = 0x1818, array(2, 4096), unordered;
        /// Lane receiver power.
        RX_POWER: u32 = 0x185c, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A64: u32 = 0x1a64, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A68: u32 = 0x1a68, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A84: u32 = 0x1a84, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A88: u32 = 0x1a88, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A98: u32 = 0x1a98, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1A9C: u32 = 0x1a9c, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1AA8: u32 = 0x1aa8, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1AB8: u32 = 0x1ab8, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1ABC: u32 = 0x1abc, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1AF8: u32 = 0x1af8, array(2, 4096), unordered;
        /// AC compensation.
        AC: u32 = 0x1b1c, array(2, 4096), unordered;
        /// RX compensation for low-power exits.
        DCC: u32 = 0x1b20, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1B34: u32 = 0x1b34, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BB0: u32 = 0x1bb0, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BB4: u32 = 0x1bb4, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BC0: u32 = 0x1bc0, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BC4: u32 = 0x1bc4, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BE8: u32 = 0x1be8, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1BF8: u32 = 0x1bf8, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1C98: u32 = 0x1c98, array(2, 4096), unordered;
        /// Per-lane PMA calibration.
        LANE_1CA4: u32 = 0x1ca4, array(2, 4096), unordered;
    }
}
hw::bitfield! {
    /// PLL power monitor.
    pub struct Power(u32) {
        ON: [2],
    }
}
hw::bitfield! {
    /// PLL lock.
    pub struct Clock(u32) {
        LOCK: [0],
    }
}
