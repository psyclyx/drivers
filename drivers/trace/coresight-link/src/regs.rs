//! Dynamic funnel and replicator apertures. linux: coresight-funnel.c
//! and coresight-replicator.c.
hw::regs! {
    /// Funnel registers.
    pub map FUNNEL {
        /// Enabled inputs and hold time.
        FUNNEL_FUNCTL: u32 = 0x000, unordered;
        /// Three-bit priority per input.
        FUNNEL_PRICTL: u32 = 0x004, unordered;
    }
}
hw::regs! {
    /// Replicator registers.
    pub map REPLICATOR {
        /// Trace group filter on output zero.
        REPLICATOR_IDFILTER0: u32 = 0x000, unordered;
        /// Trace group filter on output one.
        REPLICATOR_IDFILTER1: u32 = 0x004, unordered;
    }
}
/// Include the management page for component audits.
pub static FUNNEL_MAP: [hw::regmap::RegInfo; FUNNEL.len() + coresight::regs::MANAGEMENT.len()] =
    coresight::regs::map(FUNNEL);
/// Replicator with its management registers.
pub static REPLICATOR_MAP: [hw::regmap::RegInfo;
    REPLICATOR.len() + coresight::regs::MANAGEMENT.len()] = coresight::regs::map(REPLICATOR);
