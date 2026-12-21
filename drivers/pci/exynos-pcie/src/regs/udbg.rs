//! Exynos PCIe UDBG registers.
//! linux: `pcie-exynos-rc.h and pcie-exynos-zuma-rc-cal.c`.

hw::regs! {
    /// Exynos PCIe UDBG registers.
    pub map UDBG {
        /// External PLL gating and reset.
        CONTROL: Clock = 0xc700, unordered;
        /// External PLL lock, two-lane PHY.
        DUAL_STATUS: Dual = 0xc704, unordered;
        /// External PLL overrides.
        INIT: Initial = 0xc710, unordered;
        /// External PLL lock, one-lane PHY.
        SINGLE_STATUS: Single = 0xc734, unordered;
        /// Per-port clock overrides.
        PHY_CLOCK: u32 = 0xc800, unordered;
    }
}
hw::regs! {
    /// Auxiliary clock window, mapped directly at the PLL register.
    pub map AUXILIARY_CLOCK {
        /// Gating for an otherwise unused single-lane PHY.
        AUX_CONTROL: Clock = 0, unordered;
    }
}
hw::bitfield! {
    /// External PLL gating and reset.
    pub struct Clock(u32) {
        ENABLE: [0],
        RESET: [1],
    }
}
hw::bitfield! {
    /// External PLL lock, two-lane PHY.
    pub struct Dual(u32) {
        LOCK: [3],
    }
}
hw::bitfield! {
    /// External PLL overrides.
    pub struct Initial(u32) {
        RESET: [1],
        OVERRIDE: [8..10],
    }
}
hw::bitfield! {
    /// External PLL lock, one-lane PHY.
    pub struct Single(u32) {
        LOCK: [2],
    }
}
