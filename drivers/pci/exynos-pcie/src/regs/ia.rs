//! Exynos PCIe IA registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe IA registers.
    pub map IA {
        /// Enable the optional instruction assist engine.
        CONTROL: u32 = 0x000, unordered;
        /// Peripheral bus address of ELBI.
        ELBI: u32 = 0x030, unordered;
        /// Peripheral bus address of PMA.
        PMA: u32 = 0x034, unordered;
        /// Instruction assist self-reference.
        LOCAL: u32 = 0x038, unordered;
        /// Instruction timer configuration.
        TIMER: u32 = 0x040, unordered;
        /// Instruction assist reset.
        RESET: u32 = 0x060, unordered;
        /// Caller-supplied instruction words.
        PROGRAM: u32 = 0x100, array(960, 4), unordered;
    }
}
