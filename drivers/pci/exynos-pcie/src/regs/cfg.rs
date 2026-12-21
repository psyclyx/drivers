//! Exynos PCIe CFG registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe CFG registers.
    pub map CFG {
        /// One function's four KiB of PCI configuration space.
        SPACE: u32 = 0x000, array(1024, 4), unordered;
    }
}
