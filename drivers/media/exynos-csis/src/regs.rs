//! Link registers in Samsung `is-hw-csi-v8_0.h` and `is-hw-csi-v5_4.h`.
//! The channel arrays describe the largest bank. 5.4 has six entries.
hw::regs! {
    /// One CSIS receiver context.
    pub map CSIS {
        /// Major, minor, revision and derivative.
        VERSION: u32 = 0x000, unordered;
        /// Interleaving, PHY selection, lanes, clock gating, reset and enable.
        COMMON: u32 = 0x004, unordered;
        /// 5.4 clock control.
        CLOCK54: u32 = 0x008, unordered;
        /// Commit channel shadow registers.
        SHADOW: u32 = 0x00c, unordered;
        /// Receiver interrupt mask.
        MASK0: u32 = 0x010, unordered;
        /// Receiver error status, W1C.
        SOURCE0: u32 = 0x014, unordered;
        /// Channel interrupt summary mask.
        MASK1: u32 = 0x018, unordered;
        /// Channel summary status, W1C.
        SOURCE1: u32 = 0x01c, unordered;
        /// Frame-start channel mask.
        START_MASK: u32 = 0x020, unordered;
        /// Frame-start status, W1C.
        START: u32 = 0x024, unordered;
        /// Frame-end channel mask.
        END_MASK: u32 = 0x028, unordered;
        /// Frame-end status, W1C.
        END: u32 = 0x02c, unordered;
        /// Requested output packet filter and parallelism.
        FORMAT: u32 = 0x040, array(10,0x10), unordered;
        /// Requested output dimensions.
        SIZE: u32 = 0x044, array(10,0x10), unordered;
        /// Requested output horizontal synchronization.
        SYNC: u32 = 0x048, array(10,0x10), unordered;
        /// Active output packet filter and parallelism.
        ACTIVE_FORMAT: u32 = 0x240, array(10,0x10), unordered;
        /// Active output dimensions.
        ACTIVE_SIZE: u32 = 0x244, array(10,0x10), unordered;
        /// Active output horizontal synchronization.
        ACTIVE_SYNC: u32 = 0x248, array(10,0x10), unordered;
        /// Frame count by output.
        COUNT: u32 = 0x500, array(10,4), unordered;
        /// Selected line by output.
        LINE: u32 = 0x580, array(10,4), unordered;
        /// Efficient packet delimiter and spacer controls.
        LRTE: u32 = 0x600, unordered;
        /// Per-output lost start mask.
        LOST_START_MASK: u32 = 0x610, unordered;
        /// Per-output lost start status, W1C.
        LOST_START: u32 = 0x614, unordered;
        /// Per-output lost end mask.
        LOST_END_MASK: u32 = 0x618, unordered;
        /// Per-output lost end status, W1C.
        LOST_END: u32 = 0x61c, unordered;
        /// Per-output vertical resolution error mask.
        BAD_HEIGHT_MASK: u32 = 0x620, unordered;
        /// Per-output vertical resolution error status, W1C.
        BAD_HEIGHT: u32 = 0x624, unordered;
        /// Per-output horizontal resolution error mask.
        BAD_WIDTH_MASK: u32 = 0x628, unordered;
        /// Per-output horizontal resolution error status, W1C.
        BAD_WIDTH: u32 = 0x62c, unordered;
        /// Per-output line end mask.
        LINE_END_MASK: u32 = 0x630, unordered;
        /// Per-output line end status, W1C.
        LINE_END: u32 = 0x634, unordered;
        /// 8.0 debug interrupt mask.
        DEBUG_MASK: u32 = 0x664, unordered;
        /// 8.0 debug interrupt status, W1C.
        DEBUG: u32 = 0x668, unordered;
        /// Pixel alignment and EoTp behavior.
        OPTIONS: u32 = 0x690, unordered;
        /// Clock and data stop or ultra-low-power states.
        PHY_STATUS: u32 = 0x700, unordered;
        /// Data and clock lane enables.
        PHY: u32 = 0x704, unordered;
    }
}

/// Maximum number of mapped output channel registers.
pub const CHANNELS: usize = 10;
/// Major 5, minor 4.
pub const V54: u32 = 0x0504_0000;
/// Major 8, minor 0.
pub const V80: u32 = 0x0800_0000;
/// Mutable packet filter and path fields in one format register.
pub const FILTER: u32 = 0x001f_f7fc;
/// Mutable horizontal synchronization interval.
pub const HSYNC: u32 = 63 << 18;
/// Receiver tri-state and data lane enables.
pub const LANES: u32 = 0x1f;
/// CSIS enable bit.
pub const ENABLE: u32 = 1;
/// Active-high self-clearing soft reset.
pub const RESET: u32 = 2;
/// Automatic Q-channel gate.
pub const QCHANNEL: u32 = 1 << 20;
/// C-PHY selection.
pub const TRIOS: u32 = 1 << 21;
