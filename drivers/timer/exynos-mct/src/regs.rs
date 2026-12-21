//! linux: drivers/clocksource/exynos_mct_v3.h.
hw::regs! {
    /// Multi-core timer v3.
    pub map MCT {
        /// Input divider request.
        EXYNOS_MCT_MCT_CFG: u32 = 0x000, unordered;
        /// RTC increment.
        EXYNOS_MCT_MCT_INCR_RTCCLK: u32 = 0x004, unordered;
        /// Free-running counter enable.
        EXYNOS_MCT_MCT_FRC_ENABLE: u32 = 0x100, unordered;
        /// Low counter.
        EXYNOS_MCT_CNT_L: u32 = 0x110, unordered;
        /// High counter.
        EXYNOS_MCT_CNT_U: u32 = 0x114, unordered;
        /// Source selection.
        EXYNOS_MCT_CLKMUX_SEL: u32 = 0x120, unordered;
        /// RTC compensation.
        EXYNOS_MCT_COMPENSATE_VALUE: u32 = 0x124, unordered;
        /// IP version.
        EXYNOS_MCT_VER: u32 = 0x128, unordered;
        /// Divider acknowledgement.
        EXYNOS_MCT_DIVCHG_ACK: u32 = 0x12c, unordered;
        /// Compare low.
        EXYNOS_MCT_COMP_L: u32 = 0x200, array(12, 0x100), unordered;
        /// Compare high.
        EXYNOS_MCT_COMP_U: u32 = 0x204, array(12, 0x100), unordered;
        /// Circular mode.
        EXYNOS_MCT_COMP_MODE: u32 = 0x208, array(12, 0x100), unordered;
        /// Reload in cycles.
        EXYNOS_MCT_COMP_PERIOD: u32 = 0x20c, array(12, 0x100), unordered;
        /// Comparator enable.
        EXYNOS_MCT_COMP_ENABLE: u32 = 0x210, array(12, 0x100), unordered;
        /// Interrupt enable.
        EXYNOS_MCT_INT_ENB: u32 = 0x214, array(12, 0x100), unordered;
        /// Interrupt status and W1C.
        EXYNOS_MCT_INT_CSTAT: u32 = 0x218, array(12, 0x100), unordered;
    }
}
/// Comparator count in v3.
pub const MCT_NR_COMPS: usize = 12;
/// Interval between comparators.
pub const STRIDE: usize = 0x100;
/// Apply divider.
pub const MCT_DIV_REQ_BIT: u32 = 8;
/// Clock event lower bound, exynos_mct_starting_cpu.
pub const MIN_CYCLES: u32 = 0xf;
/// Clock event upper bound.
pub const MAX_CYCLES: u32 = 0x7fff_ffff;
/// Default divide ratio.
pub const DEFAULT_CLK_DIV: u16 = 3;
/// Fallback RTC rate.
pub const DEFAULT_RTC_CLK_RATE: u32 = 32768;
