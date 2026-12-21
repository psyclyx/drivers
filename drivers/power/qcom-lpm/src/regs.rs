//! RIMPS window, one per group. linux: drivers/cpuidle/lpm-levels.h.
hw::regs! {
    /// Relative architectural timer registers.
    pub map MAP {
        /// Control.
        TIMER_CTRL: u32 = 0x00, unordered;
        /// Countdown in ticks.
        TIMER_VAL: u32 = 0x04, unordered;
        /// Latched expiration.
        TIMER_PENDING: u32 = 0x18, unordered;
        /// Minimum residency.
        TIMER_THRESHOLD: u32 = 0x1c, unordered;
    }
}
/// Run the countdown.
pub const TIMER_CONTROL_EN: u32 = 1;
/// RIMPS counter frequency, in Hz.
pub const ARCH_TIMER_HZ: u32 = 19_200_000;
