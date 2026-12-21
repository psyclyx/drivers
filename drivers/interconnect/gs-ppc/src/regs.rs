//! Zuma performance counter registers. Linux devfreq/google/gs-ppc.c.
hw::regs! {
    /// One PPC bank.
    pub map PPC {
        /// Channel and global control.
        PMNC: u32 = 0x04, unordered;
        /// Enables set.
        CNTENS: u32 = 0x08, unordered;
        /// Enables clear.
        CNTENC: u32 = 0x0c, unordered;
        /// Counter reset.
        CNTRESET: u32 = 0x2c, unordered;
        /// Automatic operation.
        CNTAUTO: u32 = 0x30, unordered;
        /// First event count.
        PMCNT0: u32 = 0x34, unordered;
        /// Second event count.
        PMCNT1: u32 = 0x38, unordered;
        /// Cycle count.
        CCNT: u32 = 0x48, unordered;
    }
}
/// Enable cycle counter and events 0 and 1.
pub const BIT_CHVALUE: u32 = 0x8000_0003;
/// Q-channel and operation mode.
pub const BIT_REGVALUE: u32 = 1 << 24;
/// Reset the cycle and event counters.
pub const BIT_RESETALL: u32 = 6;
/// Start all enabled counters.
pub const BIT_GLBCNTEN: u32 = 1;
