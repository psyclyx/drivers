//! PMUCAL register ranges, flexpmu_cal_{local,system,cpu}_zuma.h.
use hw::Field;
hw::regs! {
    /// PMU_ALIVE system controller.
    pub map PMU {
        /// Optional CP_PMUCAL modem state.
        PMU_CP_STAT: u32 = 0x0038, unordered;
        /// External idle indicators.
        PMU_IDLE_IP: u32 = 0x03e0, array(8,4), unordered;
        /// Per-core firmware idle state.
        CPU_INFORM: u32 = 0x0860, array(9, 4), unordered;
        /// Core and cluster status.
        CPU_STATUS: u32 = 0x1004, array(15, 0x80), unordered;
        /// Primary CPU interrupt enable.
        CLUSTER0_CPU0_INT_EN: u32 = 0x1044, unordered;
        /// Local domain power request.
        CONFIGURATION: u32 = 0x1a80, array(34, 0x80), unordered;
        /// Local domain state.
        STATUS: u32 = 0x1a84, array(34, 0x80), unordered;
        /// Embedded domain control.
        EMBEDDED_G3D_OUT: u32 = 0x1ca0, unordered;
        /// Atomic top-level settings.
        TOP_OUT: u32 = 0x3920, unordered;
        /// Wake enables.
        WAKEUP_INT_EN: u32 = 0x3944, array(2, 0x20), unordered;
        /// Early wake control.
        SYSTEM_CTRL: u32 = 0x3a10, unordered;
        /// Regulator and TCXO startup timings.
        EXT_REGULATOR_DURATION: u32 = 0x3cb0, array(7, 4), unordered;
    }
}
hw::regs! {
    /// CMU retention registers by function. Unpopulated offsets are skipped.
    pub map CMU {
        /// Lock timers.
        PLL_LOCKTIME: u32 = 0x0000, array(64, 4), unordered;
        /// PLL and user mux control.
        PLL_CON: u32 = 0x0100, array(448, 4), unordered;
        /// CMU policy, thresholds and output.
        CONTROLLER_OPTION: u32 = 0x0800, array(64, 4), unordered;
        /// Clock muxes.
        CLK_CON_MUX: u32 = 0x1000, array(512, 4), unordered;
        /// Dividers.
        CLK_CON_DIV: u32 = 0x1800, array(512, 4), unordered;
        /// Gate controls.
        QCH_CON: u32 = 0x3000, array(256, 4), unordered;
        /// Read-only Q-channel information.
        DBG_NFO_QCH_CON: u32 = 0x7000, array(175, 4), unordered;
    }
}
hw::regs! {
    /// Bus gating and memory control.
    pub map SYSREG {
        /// Bus and memory dynamic gating.
        DRCG_EN: u32 = 0x0104, array(3, 4), unordered;
        /// Device-specific gating option.
        OPTION: u32 = 0x0400, unordered;
    }
}
hw::regs! {
    /// Bidirectional interrupt router.
    pub map INTERRUPT {
        /// Group enable.
        INTR_BID_ENABLE: u32 = 0x0000, array(32, 0x100), unordered;
        /// Pending sources.
        INTR_BID_PEND: u32 = 0x0008, array(32, 0x100), unordered;
        /// Acknowledge asserted sources.
        INTR_BID_CLEAR: u32 = 0x000c, array(32, 0x100), unordered;
    }
}
hw::regs! {
    /// Memory power management.
    pub map DMC {
        /// DRAM power policy.
        PWRMGMT_MODE2: u32 = 0xf240, unordered;
    }
}
/// Enable in the PLL control register.
pub const PLL_ENABLE: u32 = 1 << 31;
/// Hardware lock indication.
pub const PLL_STABLE: Field<u32> = Field::bit(29);

hw::regs! {
    /// Nonsecure CPU resume page, exynos-cpupm.c.
    pub map NSCODE{
        /// Per-logical-CPU power state.
        CPU_STATE: u32 = 0x2c, array(9,4), unordered;
    }
}
/// Firmware abandoned a low-power transition.
pub const CANCEL_FLAG: u32 = 1 << 5;
