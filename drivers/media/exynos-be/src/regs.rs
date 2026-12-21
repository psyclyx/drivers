//! Local processor registers, separate from [pablo_cmdq::regs].

pub mod mcfp;
pub mod rgbp;
pub mod yuvp;
hw::regs! {
    /// Common FIFO and loader register locations.
    pub map COMMON {
        /// Live input FIFO gate.
        INPUT: u32 = 0x1000, unordered;
        /// Stall, recovery and debug controls.
        INPUT_CONFIG: u32 = 0x1004, unordered;
        /// Input frame blank interval.
        INPUT_VBLANK: u32 = 0x100c, unordered;
        /// Input horizontal and pixel blank intervals.
        INPUT_INTERVAL: u32 = 0x1010, unordered;
        /// Primary output FIFO gate.
        OUTPUT: u32 = 0x1200, unordered;
        /// Output stall and debug controls.
        OUTPUT_CONFIG: u32 = 0x1204, unordered;
        /// Output frame blank interval.
        OUTPUT_VBLANK: u32 = 0x120c, unordered;
        /// Output horizontal and pixel blank intervals.
        OUTPUT_INTERVAL: u32 = 0x1210, unordered;
        /// Command-loader DMA enable.
        LOADER: u32 = 0x1600, unordered;
    }
}
