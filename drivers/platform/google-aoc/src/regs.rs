//! linux: aoc_v1.c, request_aoc_on and wait_for_aoc_status.
hw::regs! {
    /// AOC_REQ window.
    pub map REQUEST {
        /// Power request.
        REQ: u32 = 0x00, unordered;
        /// Request acknowledgment.
        STATUS: u32 = 0x40, unordered;
    }
}

// Linux aoc.h AOC_PCU_WATCHDOG_* offsets relative to aoc_pcu_base.
hw::regs! {
    /// PCU watchdog window.
    pub map PCU {
        /// Watchdog control, key-enabled flag in bit 2.
        WATCHDOG_CONTROL:u32=0x3000;
        /// Watchdog configuration key.
        WATCHDOG_KEY:u32=0x3004, unordered;
        /// Countdown in watchdog clock ticks.
        WATCHDOG_VALUE:u32=0x3008, unordered;
    }
}
