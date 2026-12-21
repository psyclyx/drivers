//! Exynos PCIe SYSREG registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe SYSREG registers.
    pub map SYSREG {
        /// Dual-lane port AXI shareability.
        SHARE_DUAL: u32 = 0x704, unordered;
        /// Single-lane port AXI shareability.
        SHARE_SINGLE: u32 = 0x730, unordered;
    }
}
