//! Message RAM the always-on processor writes.
//! linux: qcom_stats.c, sys_pm_vx.c.
hw::regs! {
    /// `ram@c3f0000`.
    pub map STATS {
        /// Three sleep records of eight words. linux: stats_offset.
        SLEEP: u32 = 0x48, array(24, 4), unordered;
        /// [`MAGIC`].
        DDR_MAGIC: u32 = 0xb8, unordered;
        /// Number of modes.
        DDR_MODES: u32 = 0xbc, unordered;
        /// First of the modes, four words each. The answers to messages
        /// follow behind the last one.
        DDR_ENTRY: u32 = 0xc0, array(108, 4), unordered;
    }
}
hw::regs! {
    /// `sys-pm-vx@c320000`.
    pub map VIOLATORS {
        /// Kind and size of the log.
        VX_MODE: VxMode = 0x0, unordered;
        /// How it was taken.
        VX_FLAGS: VxFlags = 0x4, unordered;
        /// Lines: a timestamp, then one byte for each client.
        VX_LOG: u32 = 0x8, array(254, 4), unordered;
    }
}
hw::bitfield! {
    /// linux: VX_MODE_*.
    pub struct VxMode(u32) {
        /// See [`Mode`](crate::Mode).
        TYPE: [0..8],
        /// Room for that many lines.
        LINES: [8..16],
    }
}
hw::bitfield! {
    /// linux: VX_FLAG_*.
    pub struct VxFlags(u32) {
        /// Milliseconds.
        DURATION: [0..16],
        /// Timestamps have lost that many bits.
        SHIFT: [16..24],
        /// Lines gathered before they are written out.
        FLUSH: [24..32],
    }
}
/// linux: DDR_STATS_MAGIC_KEY.
pub const MAGIC: u32 = 0xa115_7a75;
