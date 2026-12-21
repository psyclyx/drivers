//! linux: drivers/devfreq/bimc-bwmon.c MON2 layout.
hw::regs! {
    /// Global interrupt concentrator.
    pub map GLOBAL {
        /// Latched port events.
        GLB_INT_STATUS: u32 = 0x100, unordered;
        /// Clear port events.
        GLB_INT_CLR: u32 = 0x108, unordered;
        /// Port interrupt enables.
        GLB_INT_EN: u32 = 0x10c, unordered;
    }
}
hw::regs! {
    /// BIMC sampling monitor.
    pub map MONITOR {
        /// Local status.
        MON_INT_STATUS: u32 = 0x100, unordered;
        /// Local acknowledgment.
        MON_INT_CLR: u32 = 0x108, unordered;
        /// Local enables.
        MON_INT_EN: u32 = 0x10c, unordered;
        /// Master ID mask.
        MON_MASK: u32 = 0x298, unordered;
        /// Master ID match.
        MON_MATCH: u32 = 0x29c, unordered;
        /// Enable and throttle.
        MON2_EN: u32 = 0x2a0, unordered;
        /// Clear counters or all state.
        MON2_CLEAR: u32 = 0x2a4, unordered;
        /// Window length in timer ticks.
        MON2_SW: u32 = 0x2a8, unordered;
        /// Upper threshold.
        MON2_THRES_HI: u32 = 0x2ac, unordered;
        /// Middle threshold.
        MON2_THRES_MED: u32 = 0x2b0, unordered;
        /// Lower threshold.
        MON2_THRES_LO: u32 = 0x2b4, unordered;
        /// Counter operations.
        MON2_ZONE_ACTIONS: u32 = 0x2b8, unordered;
        /// Count thresholds.
        MON2_ZONE_CNT_THRES: u32 = 0x2bc, unordered;
        /// Current byte count.
        MON2_BYTE_CNT: u32 = 0x2d0, unordered;
        /// Current timer.
        MON2_WIN_TIMER: u32 = 0x2d4, unordered;
        /// Four zone counts.
        MON2_ZONE_CNT: u32 = 0x2d8, unordered;
        /// Peak counts.
        MON2_ZONE_MAX: u32 = 0x2e0, array(4, 4), unordered;
    }
}
/// Enable counting.
pub const ENABLE_MASK: u32 = 1;
/// Throttle range.
pub const THROTTLE_MASK: u32 = 0x1f;
/// Throttle field.
pub const THROTTLE_SHIFT: u32 = 16;
/// Local zone events.
pub const MON2_INT_STATUS_MASK: u32 = 0xf0;
/// First zone.
pub const MON2_INT_STATUS_SHIFT: u32 = 4;
/// Reset counters.
pub const MON_CLEAR_BIT: u32 = 1;
/// Full reset.
pub const MON_CLEAR_ALL_BIT: u32 = 2;
/// Maximum window ticks.
pub const SAMPLE_WIN_LIM: u32 = 0xff_ffff;
/// Increment zones one to three, clear lower counters and ignore zero.
pub const ZONE_ACTIONS: u32 = 0x9525_0901;
