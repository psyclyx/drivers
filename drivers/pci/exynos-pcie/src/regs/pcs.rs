//! Exynos PCIe PCS registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe PCS registers.
    pub map PCS {
        /// XO clock overrides.
        XO: u32 = 0x008, unordered;
        /// P1 timing.
        P1: u32 = 0x100, unordered;
        /// P1 transition timing.
        P1_STEP: u32 = 0x104, unordered;
        /// L1 exit adjustment.
        L1_EXIT: u32 = 0x110, unordered;
        /// P1 idle timing.
        P1_IDLE: u32 = 0x114, unordered;
        /// P1.2 timing.
        P12: u32 = 0x124, unordered;
        /// PCS power transition.
        POWER: u32 = 0x150, unordered;
        /// Clock request policy.
        CLKREQ: u32 = 0x154, unordered;
        /// Transition timer 1.
        TIMER1: u32 = 0x174, unordered;
        /// Transition timer 2.
        TIMER2: u32 = 0x178, unordered;
        /// Transition timer 3.
        TIMER3: u32 = 0x17c, unordered;
        /// Current power state.
        STATE: u32 = 0x188, unordered;
        /// PHY timing.
        TIMING: u32 = 0x190, unordered;
        /// TX deemphasis configurations.
        EMPHASIS: u32 = 0x4cc, array(9, 4), unordered;
    }
}
