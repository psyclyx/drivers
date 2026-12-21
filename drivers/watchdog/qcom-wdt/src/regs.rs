//! Qualcomm watchdog layout. linux: qcom_soc_wdt.c and soc/qcom/watchdog.h.
hw::regs! {
    /// APSS watchdog timer.
    pub map WDT {
        /// Reload counter and acknowledge bark.
        WDT0_RST: u32 = 0x04, unordered;
        /// Enable and wake control.
        WDT0_EN: u32 = 0x08, unordered;
        /// Boot cause and elapsed ticks.
        WDT0_STS: u32 = 0x0c, unordered;
        /// Warning threshold.
        WDT0_BARK_TIME: u32 = 0x10, unordered;
        /// Reset threshold.
        WDT0_BITE_TIME: u32 = 0x14, unordered;
    }
}
/// Nominal watchdog tick frequency.
pub const WDT_HZ: u32 = 32_765;
/// Counter enable.
pub const EN: u32 = 1;
/// Wake-capable warning.
pub const UNMASKED_INT_EN: u32 = 2;
/// Last reset was a watchdog bite.
pub const CARDRESET: u32 = 1;
/// Twenty-bit elapsed counter after shifting WDT0_STS right one.
pub const COUNT_MASK: u32 = 0x000f_ffff;
