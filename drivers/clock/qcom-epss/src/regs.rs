//! linux: qcom-cpufreq-hw.c and cpucp-l3.c.
use crate::{Error, Result};
use hw::{Mmio, mmio::Reg};
hw::regs! {
    /// One CPU cluster.
    pub map EPSS {
        /// Domain enable.
        REG_ENABLE: u32 = 0x000, unordered;
        /// Current XO multiplier.
        REG_DOMAIN_STATE: u32 = 0x020, unordered;
        /// Frequency and core count.
        REG_FREQ_LUT: u32 = 0x100, array(40, 4), unordered;
        /// Voltage in millivolts.
        REG_VOLT_LUT: u32 = 0x200, array(40, 4), unordered;
        /// Firmware interrupt enables.
        REG_INTR_EN: u32 = 0x304, unordered;
        /// Limit acknowledgment.
        REG_INTR_CLR: u32 = 0x308, unordered;
        /// Limit sources.
        REG_INTR_STATUS: u32 = 0x30c, unordered;
        /// Cluster performance request.
        REG_PERF_STATE: u32 = 0x320, unordered;
        /// Shared counter followed by per-core counters.
        REG_CYCLE_CNTR: u32 = 0x3c4, array(8, 4), unordered;
    }
}
hw::regs! {
    /// L3 voting windows.
    pub map CPUCP {
        /// Cluster-wide vote.
        L3_SHARED: u32 = 0x0090, unordered;
        /// Frequency.
        L3_LUT: u32 = 0x0100, array(40, 4), unordered;
        /// First cluster per-core votes.
        L3_DOMAIN1: u32 = 0x1090, array(6, 4), unordered;
        /// Second cluster per-core votes.
        L3_DOMAIN2: u32 = 0x2090, array(2, 4), unordered;
    }
}
hw::regs! {
    /// One PDMEM or SDPM window.
    pub map AUX {
        /// Performance index or frequency in MHz.
        PERF_LOCK: u32 = 0x0, unordered;
    }
}
/// CPU source selector.
pub const LUT_SRC: u32 = 0xc000_0000;
/// XO multiplier.
pub const LUT_L_VAL: u32 = 0xff;
/// Core limit.
pub const LUT_CORE_COUNT: u32 = 0x0007_0000;
/// Millivolts.
pub const LUT_VOLT: u32 = 0xfff;
/// Throttling asserted.
pub const GT_IRQ_STATUS: u32 = 4;
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
