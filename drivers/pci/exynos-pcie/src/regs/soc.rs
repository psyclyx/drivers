//! Exynos PCIe SOC registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe SOC registers.
    pub map SOC {
        /// Level clock mode.
        MODE: u32 = 0x4000, unordered;
        /// PHY reference input.
        REFCLK: Reference = 0x4004, unordered;
    }
}
hw::bitfield! {
    /// PHY reference input.
    pub struct Reference(u32) {
        TCXO: [2],
        SOURCE: [4..6],
    }
}
