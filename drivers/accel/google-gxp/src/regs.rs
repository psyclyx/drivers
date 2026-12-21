//! linux: callisto/{csrs,lpm}.h and gxp-bpm.h.
hw::regs! {
    /// Processor and power manager CSR aperture.
    pub map CALLISTO {
        /// Local power manager revision.
        LPM_VERSION: u32 = 0x40000, unordered;
        /// Sequencer instruction words.
        LPM_OPS: u32 = 0x40800, array(192,4), unordered;
        /// Enable clock gating.
        PSM_ENABLE_STATE1: u32 = 0x41180, array(5,0x1000), unordered;
        /// Enable retention.
        PSM_ENABLE_STATE2: u32 = 0x41280, array(5,0x1000), unordered;
        /// Enable power gating.
        PSM_ENABLE_STATE3: u32 = 0x41380, array(5,0x1000), unordered;
        /// First sequencer delay.
        PSM_DMEM_0: u32 = 0x41600, array(5,0x1000), unordered;
        /// Second sequencer delay.
        PSM_DMEM_1: u32 = 0x41604, array(5,0x1000), unordered;
        /// Automatic or forced power mode.
        PSM_CFG: u32 = 0x41680, array(5,0x1000), unordered;
        /// Start a local power state operation.
        PSM_START: u32 = 0x41684, array(5,0x1000), unordered;
        /// Current, valid and initialized state.
        PSM_STATUS: u32 = 0x41688, array(5,0x1000), unordered;
        /// Manual sequencer ownership.
        PSM_DEBUG_CFG: u32 = 0x4168c, array(5,0x1000), unordered;
        /// Processor handshake status.
        PSM_GPIN_LO_RD: u32 = 0x416a0, array(5,0x1000), unordered;
        /// Processor reset and request override.
        PSM_GPOUT_LO_WRT: u32 = 0x416a8, array(5,0x1000);
        /// Current processor control outputs.
        PSM_GPOUT_LO_RD: u32 = 0x416b0, array(5,0x1000), unordered;
        /// Accelerator silicon revision.
        AURORA_REVISION: u32 = 0x80000, unordered;
        /// Watchdog enable and clear.
        WDOG_CONTROL: u32 = 0x86000, unordered;
        /// Watchdog update key.
        WDOG_KEY: u32 = 0x86004, unordered;
        /// Current watchdog counter.
        WDOG_VALUE: u32 = 0x86008, unordered;
        /// Boot milestone written by the MCU.
        MCU_BOOT_STAGE: u32 = 0x97000, unordered;
        /// Clear a stale core or management wake request.
        DOORBELL_CLEAR: u32 = 0xc0008, array(4,0x1000), unordered;
        /// Enable instruction bus performance monitoring.
        BPM_CONFIG: u32 = 0x0028_0000, unordered;
        /// Monitor event type.
        BPM_CNTR_CONFIG: u32 = 0x0028_0018, unordered;
        /// Instruction read transaction count.
        BPM_SNAPSHOT: u32 = 0x0028_0098, unordered;
        /// Start or stop a measurement.
        MCU_PROFILING_CONDITION: u32 = 0x0028_4010, unordered;
    }
}

hw::regs! {
    /// Separate system shareability register aperture.
    pub map SYSREG {
        /// Aurora fabric shareability controls.
        SHAREABILITY: u32 = 0x000, array(2,4), unordered;
    }
}
