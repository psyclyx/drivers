//! linux: dt-bindings/soc/google/zumapro-bcl.h.
//! Offsets 0x838, 0x83c and 0x848 have different roles across banks.
hw::regs! {
    /// Clock divider bank, relative to the selected domain.
    pub map DIVIDER {
        /// Clock output selector.
        CLKOUT: u32 = 0x810, unordered;
        /// Divider step configuration.
        STEP: u32 = 0x830, unordered;
        /// Voltage droop filter, CPU0 ratio or Aurora status.
        FILTER: u32 = 0x838, unordered;
        /// Little cluster divider status.
        LITTLE_STATUS: u32 = 0x83c, unordered;
        /// Heavy-load step ratio.
        HEAVY: u32 = 0x840, unordered;
        /// Light-load step ratio.
        LIGHT: u32 = 0x844, unordered;
        /// Middle and big cluster status.
        CPU_STATUS: u32 = 0x848, unordered;
        /// TPU divider status.
        TPU_STATUS: u32 = 0x850, unordered;
        /// Graphics domain divider status.
        GRAPHICS_STATUS: u32 = 0x854, unordered;
    }
}
hw::regs! {
    /// Cluster zero system registers.
    pub map SYSREG {
        /// Big cluster dispatch block.
        BIG_DISPATCH: u32 = 0x1588, unordered;
        /// Middle cluster dispatch block.
        MID_DISPATCH: u32 = 0x158c, unordered;
    }
}
hw::regs! {
    /// Status registers read through the PMU.
    pub map PMU {
        /// Middle cluster non-CPU state.
        MID_STATE: u32 = 0x1508, unordered;
        /// Big cluster non-CPU state.
        BIG_STATE: u32 = 0x1708, unordered;
        /// Graphics domain state.
        GRAPHICS_STATE: u32 = 0x1a88, unordered;
        /// Aurora domain state.
        AUR_STATE: u32 = 0x2308, unordered;
        /// TPU domain state.
        TPU_STATE: u32 = 0x2508, unordered;
    }
}
