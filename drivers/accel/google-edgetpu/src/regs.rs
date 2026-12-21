//! linux: rio/config-{csrs,mailbox}.h. The processor view begins at
//! TPU_TOP + [CPUNS]. Dedicated and external mailbox views each begin at
//! their context-enable register. The SYSREG view has its own origin.
/// Start of the nonsecure CPU block relative to TPU_TOP.
pub const CPUNS: usize = 0x001a_0000;
/// First context offset from TPU_TOP.
pub const MBOX_BASE: usize = 0x30000;
/// Context aperture and index stride.
pub const MBOX_CSRS_SIZE: usize = 0x2000;
/// Index of the first peer-controlled context.
pub const EXT_MAILBOX_START: u32 = 16;
/// Number of external contexts.
pub const NUM_EXT_MAILBOXES: usize = 3;
/// First external aperture relative to TPU_TOP.
pub const EXTERNAL: usize = MBOX_BASE + EXT_MAILBOX_START as usize * MBOX_CSRS_SIZE;
/// Local sequencer bank stride.
pub const PSM_STRIDE: usize = 0x1000;
hw::regs! {
    /// Nonsecure CPU, local power manager and TPU top.
    pub map RIO {
        /// Free-running processor timestamp. Use native 64-bit MMIO.
        CPUNS_TIMESTAMP: u64 = 0x1c0, unordered;
        /// DVFS transition trigger.
        TRIGGER_CSR_EVENTS_EN_5_HI: u32 = 0x2012c, unordered;
        /// Power sequencer instruction words.
        LPM_IMEM_OPS: u32 = 0x20800, array(203,4), unordered;
        /// Automatic or manual sequencing.
        PSM0_CFG: u32 = 0x21700, array(4,0x1000), unordered;
        /// Initiate a state transition.
        PSM0_START: u32 = 0x21704, array(4,0x1000), unordered;
        /// State validity and completion.
        PSM0_STATUS: u32 = 0x21708, array(4,0x1000), unordered;
        /// State table 0 transition 1 target.
        PSM1_NEXT_STATE: u32 = 0x22020, unordered;
        /// Sequence for state table 0 transition 1.
        PSM1_SEQ_ADDR: u32 = 0x22024, unordered;
        /// Event index for state table 0 transition 1.
        PSM1_TRIGGER_NUM: u32 = 0x22030, unordered;
        /// Enable the transition trigger.
        PSM1_TRIGGER_EN: u32 = 0x22034, unordered;
        /// Hardware control and gated status.
        LPM_CONTROL: u32 = 0x30020, unordered;
        /// Core gating state and control source.
        LPM_CORE_CSR: u32 = 0x30028, unordered;
        /// Cluster gating state.
        LPM_CLUSTER_CSR: u32 = 0x30030, array(2,8), unordered;
        /// Clock gate enable mask.
        TOP_CLOCK_GATE_CONTROL_CSR: u32 = 0x30068, unordered;
    }
}

hw::regs! {
    /// TPU system registers.
    pub map SYSREG {
        /// Read and write cache sharing policy.
        SHAREABILITY: u32 = 0x700, array(2,4), unordered;
    }
}

hw::regs! {
    /// Optional TPU clock status aperture.
    pub map CMU {
        /// Read-only PLL multiplier field.
        PLL_CON3: u32 = 0x10c, unordered;
    }
}
