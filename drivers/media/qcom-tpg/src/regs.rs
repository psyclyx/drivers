//! TOP generator v1.0.1 offsets from `cam_top_tpg101.h`.
//! Slot n is dword n within each of the three four-word banks.

/// Revision expected by `cam_top_tpg_core.c`.
pub const V101: u32 = 0x1000_0001;

hw::regs! {
    /// Generator aperture.
    pub map TPG {
        /// Revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Hardware status.
        HW_STATUS: u32 = 0x004, unordered;
        /// Lane mode and packet enables.
        CTRL: u32 = 0x060, unordered;
        /// Virtual channel and slot count.
        VC_CFG0: u32 = 0x064, unordered;
        /// Horizontal and vertical blanking.
        VC_CFG1: u32 = 0x068, unordered;
        /// Pseudo-random start state.
        LFSR_SEED: u32 = 0x06c, unordered;
        /// Slot widths and heights.
        GEOMETRY: u32 = 0x070, array(4,4), unordered;
        /// CSI data types.
        DT: u32 = 0x080, array(4,4), unordered;
        /// Encoder and pattern.
        PAYLOAD: u32 = 0x090, array(4,4), unordered;
        /// Color bar mode.
        COLOR_BAR_CFG: u32 = 0x0a0, unordered;
        /// Pixel mosaic.
        COMMON_GEN_CFG: u32 = 0x0a4, unordered;
        /// Vertical blanking interval.
        VBI_CFG: u32 = 0x0a8, unordered;
        /// Test bus.
        TEST_BUS_CTRL: u32 = 0x0f8, unordered;
        /// Spare.
        SPARE: u32 = 0x0fc, unordered;
    }
}

hw::regs! {
    /// Shared camera top registers.
    pub map TOP {
        /// One source selection bit per generator.
        MUX: u32 = 0x01c, unordered;
    }
}
