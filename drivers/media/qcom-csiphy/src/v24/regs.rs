//! Registers of CSIPHY 2.4.0 from `cam_csiphy_2_4_0_hwreg.h`. Eight lane
//! banks of 0x200 bytes hold digital and analogue words together, and the
//! common block sits above them at 0x1000.

hw::regs! {
    /// CSIPHY 2.4.0, offsets relative to the mapping.
    pub map CSIPHY_V24 {
        /// Every word of the eight lane banks (`csiphy_ln_offsets`).
        LANE: u32 = 0x000, array(1024, 4), unordered;
        /// Common reset and the release code of each mode.
        CMN_CTRL0: u32 = 0x1000, unordered;
        /// Lane enables (`csiphy_lane_en_reg_2_4_0`).
        LANE_ENABLE: u32 = 0x1014, unordered;
        /// Common bias enable.
        CMN_CTRL6: u32 = 0x1018, unordered;
        /// Common operating configuration.
        CMN_CTRL7: u32 = 0x101c, unordered;
        /// Commit latched IRQ clears with a pulse.
        GLOBAL_IRQ_CMD: u32 = 0x1028, unordered;
        /// Per-bank interrupt enables.
        IRQ_MASK: u32 = 0x102c, array(11, 4), unordered;
        /// Staged status acknowledgements.
        IRQ_CLEAR: u32 = 0x1058, array(11, 4), unordered;
        /// Common control word 33.
        CMN_CTRL33: u32 = 0x1084, unordered;
        /// Common control word 35, the phase selection.
        CMN_CTRL35: u32 = 0x108c, unordered;
        /// Latched interrupt bits.
        IRQ_STATUS: u32 = 0x1138, array(11, 4), unordered;
        /// Reference generator state (`refgen_status_offset`).
        REFGEN_STATUS: u32 = 0x1184, unordered;
    }
}

/// `CSPIHY_REFGEN_STATUS_BIT`.
pub const REFGEN_READY: hw::Field<u32> = hw::Field::new(7, 1);
/// Bytes between the banks of neighbouring lanes.
pub const BANK: usize = 0x200;
/// Offset of `cphy_lane_status` inside a trio's bank.
pub const TRIO_STATUS: usize = 0x158;

/// One word of a lane bank.
#[inline]
#[must_use]
pub const fn lane(bank: usize, offset: usize) -> hw::Reg<u32> {
    LANE.at((bank * BANK + offset) / 4, 4)
}
