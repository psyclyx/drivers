//! Registers, as offsets into the two windows of the device tree node.
//! linux: drivers/perf/arm_smmu_pmu.c.
hw::regs! {
    /// First window. The counters start at its second page.
    pub map MAP {
        /// Counters of 32 bits. linux: SMMU_PMCG_EVCNTR.
        COUNTER: u32 = 0x1000, array(32, 4), unordered;
        /// The same as wider counters.
        COUNTER_WIDE: u64 = 0x1000, array(32, 8), unordered;
        /// Event of a counter. linux: SMMU_PMCG_EVTYPER.
        EVENT: u32 = 0x1400, array(32, 4), unordered;
        /// Control of a counter group. linux: SMMU_PMCG_CGCR.
        GROUP: u32 = 0x1800, array(32, 4), unordered;
        /// Stream match of a counter group. linux: SMMU_PMCG_SMR.
        STREAM: u32 = 0x1a00, array(32, 4), unordered;
        /// Enable counters.
        ENABLE_SET: u32 = 0x1c00, unordered;
        /// Disable counters.
        ENABLE_CLEAR: u32 = 0x1c20, unordered;
        /// Enable overflow interrupts.
        IRQ_SET: u32 = 0x1c40, unordered;
        /// Disable overflow interrupts.
        IRQ_CLEAR: u32 = 0x1c60, unordered;
        /// Acknowledge overflows.
        OVERFLOW_CLEAR: u32 = 0x1c80, unordered;
        /// Counters that overflowed. linux: SMMU_PMCG_OVSSET0.
        OVERFLOW: u32 = 0x1cc0, unordered;
        /// Number and size of counters. linux: SMMU_PMCG_CFGR.
        CONFIG: u32 = 0x1e00, unordered;
        /// Bit 0 lets counters run. linux: SMMU_PMCG_CR.
        CONTROL: u32 = 0x1e04, unordered;
        /// Implemented events. linux: SMMU_PMCG_CEID0.
        EVENTS: u32 = 0x1e20, unordered;
    }
}
hw::regs! {
    /// Second window: statistics of the translation control unit.
    pub map STATISTICS {
        /// Event counts, see [`crate::Stat`]. linux: SMMU_STATS_NS_OFFSET.
        STAT: u32 = 0x588, array(21, 4), unordered;
    }
}
/// Bytes of the first window.
pub const WINDOW: usize = 0x2000;
/// Bytes of the second window.
pub const STATISTICS_WINDOW: usize = 0x5dc;
/// Offset of the statistics control in the first window. Only the secure
/// monitor writes it. linux: SMMU_STATS_CFG.
pub const STAT_CONTROL: u64 = 0x584;
/// Offset of the context bank selection. linux: SMMU_STATS_CB_CFG.
pub const STAT_BANKS: u64 = 0x690;
/// Let a group count. linux: SMMU_CGCR_ENABLE.
pub const GROUP_ENABLE: u32 = 1 << 11;
/// Count only what the stream match selects. linux: SMMU_STREAM_ID_FILTER.
pub const GROUP_FILTER: u32 = 1 << 8;
