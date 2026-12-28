//! Registers of the TPG 1.0.4 from `tpg_hw_v_1_4_0.h`. Each of the four
//! virtual channel slots takes 0x60 bytes, each data type slot 0x0c.

hw::regs! {
    /// Generator aperture.
    pub map TPG_V14 {
        /// Revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Hardware status.
        HW_STATUS: u32 = 0x004, unordered;
        /// Channel count, lanes, phase mode and interleaving.
        CTRL: u32 = 0x064, unordered;
        /// Frame count, data type count and channel number.
        VC_CFG0: u32 = 0x068, array(4, 0x60), unordered;
        /// Pseudo-random start state.
        VC_LFSR_SEED: u32 = 0x06c, array(4, 0x60), unordered;
        /// Horizontal blanking in clocks.
        VC_HBI_CFG: u32 = 0x070, array(4, 0x60), unordered;
        /// Vertical blanking in lines.
        VC_VBI_CFG: u32 = 0x074, array(4, 0x60), unordered;
        /// Colour bar mode and rotation.
        VC_COLOR_BARS_CFG: u32 = 0x078, array(4, 0x60), unordered;
        /// The twelve data type words of channel slot 0: geometry, data type
        /// and payload for each of four types.
        VC0_DT: u32 = 0x07c, array(12, 4), unordered;
        /// Line skip pattern.
        VC_THROTTLE: u32 = 0x0ac, array(4, 0x60), unordered;
        /// Gain of channel slots 1 to 3.
        VC_GAIN_CFG: u32 = 0x0c0, array(3, 0x60), unordered;
        /// Line offsets of channel slots 1 to 3 in a staggered exposure.
        VC_SHDR_CFG: u32 = 0x0c4, array(3, 0x60), unordered;
        /// The data type words of channel slot 1.
        VC1_DT: u32 = 0x0dc, array(12, 4), unordered;
        /// The data type words of channel slot 2.
        VC2_DT: u32 = 0x13c, array(12, 4), unordered;
        /// The data type words of channel slot 3.
        VC3_DT: u32 = 0x19c, array(12, 4), unordered;
        /// Done and register-update status.
        TOP_IRQ_STATUS: u32 = 0x1e0, unordered;
        /// Interrupt enables.
        TOP_IRQ_MASK: u32 = 0x1e4, unordered;
        /// Staged acknowledgements.
        TOP_IRQ_CLEAR: u32 = 0x1e8, unordered;
        /// Applies the staged acknowledgements.
        IRQ_CMD: u32 = 0x1f0, unordered;
        /// Test enable and reset commands.
        CTRL_CMD: u32 = 0x1f4, unordered;
    }
}

/// Generation finished (`tpg_done_status_shift`).
pub const TPG_DONE: u32 = 1 << 0;
/// Registers taken over (`rup_done_status_shift`).
pub const RUP_DONE: u32 = 1 << 1;
/// `test_en_cmd_shift` of [`CTRL_CMD`].
pub const TEST_EN: u32 = 1 << 4;
/// `hw_reset_shift` of [`CTRL_CMD`].
pub const HW_RESET: u32 = 1 << 0;

/// Word `field` of data type slot `dt` in channel slot `vc`.
#[inline]
#[must_use]
pub const fn dt(vc: usize, dt: usize, field: usize) -> hw::Reg<u32> {
    VC0_DT.at(vc, 0x60).at(dt * 3 + field, 4)
}
