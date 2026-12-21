//! Zuma watchdog offsets and fields. linux: drivers/watchdog/s3c2410_wdt.c.
hw::regs! {
    /// One watchdog cluster.
    pub map WDT {
        /// Control.
        S3C2410_WTCON: u32 = 0x00, unordered;
        /// Reload.
        S3C2410_WTDAT: u32 = 0x04, unordered;
        /// Live count.
        S3C2410_WTCNT: u32 = 0x08, unordered;
        /// Interrupt clear.
        S3C2410_WTCLRINT: u32 = 0x0c, unordered;
        /// Refresh window.
        EXYNOS_WTMINCNT: u32 = 0x10, unordered;
    }
}
/// Counter limit.
pub const S3C2410_WTCNT_MAXCNT: u32 = 0xffff;
/// Reset enable.
pub const S3C2410_WTCON_RSTEN: u32 = 1;
/// Interrupt enable.
pub const S3C2410_WTCON_INTEN: u32 = 4;
/// Divide by 16.
pub const S3C2410_WTCON_DIV16: u32 = 0;
/// Divide by 128.
pub const S3C2410_WTCON_DIV128: u32 = 0x18;
/// Counter enable.
pub const S3C2410_WTCON_ENABLE: u32 = 0x20;
/// Divider minus one.
pub const S3C2410_WTCON_PRESCALE_MASK: u32 = 0xff00;
/// Mask debug acknowledge.
pub const EXYNOS_WTCON_DBGACK_MASK: u32 = 0x0001_0000;
/// Windowed watchdog.
pub const EXYNOS_WTCON_WINDOWED_WD: u32 = 0x0010_0000;
/// Window-to-counter ratio.
pub const WINDOW_MULTIPLIER: u32 = 2;
