//! PHY 1.2.5 registers from Linux `cam_csiphy_1_2_5_hwreg.h`.
//! Lane banks 0,2,4,6 and 7 are D-PHY data and clock. Banks 1,3,5
//! serve C-PHY. Each has a corresponding analogue control slice.

hw::regs! {
    /// CSIPHY 1.2.5, register offsets relative to lane bank 0.
    pub map CSIPHY {
        /// Lane local configuration word 0.
        LANE_CFG0: u32 = 0x000, array(8,0x100), unordered;
        /// Lane local configuration word 1.
        LANE_CFG1: u32 = 0x004, array(8,0x100), unordered;
        /// Lane local configuration word 2.
        LANE_CFG2: u32 = 0x008, array(8,0x100), unordered;
        /// Lane local configuration word 3.
        LANE_CFG3: u32 = 0x00c, array(8,0x100), unordered;
        /// Lane local configuration word 4.
        LANE_CFG4: u32 = 0x010, array(8,0x100), unordered;
        /// Lane local configuration word 5.
        LANE_CFG5: u32 = 0x014, array(8,0x100), unordered;
        /// Lane local configuration word 6.
        LANE_CFG6: u32 = 0x018, array(8,0x100), unordered;
        /// Lane local configuration word 7.
        LANE_CFG7: u32 = 0x01c, array(8,0x100), unordered;
        /// Lane local configuration word 8.
        LANE_CFG8: u32 = 0x020, array(8,0x100), unordered;
        /// Lane local configuration word 9.
        LANE_CFG9: u32 = 0x024, array(8,0x100), unordered;
        /// Lane local configuration word 10.
        LANE_CFG10: u32 = 0x028, array(8,0x100), unordered;
        /// Lane local configuration word 11.
        LANE_CFG11: u32 = 0x02c, array(8,0x100), unordered;
        /// Lane local configuration word 12.
        LANE_CFG12: u32 = 0x030, array(8,0x100), unordered;
        /// Lane local configuration word 13.
        LANE_CFG13: u32 = 0x034, array(8,0x100), unordered;
        /// Lane local configuration word 14.
        LANE_CFG14: u32 = 0x038, array(8,0x100), unordered;
        /// Lane local configuration word 15.
        LANE_CFG15: u32 = 0x03c, array(8,0x100), unordered;
        /// Lane local configuration word 17.
        LANE_CFG17: u32 = 0x044, array(8,0x100), unordered;
        /// Lane local configuration word 20.
        LANE_CFG20: u32 = 0x050, array(8,0x100), unordered;
        /// Lane local configuration word 23.
        LANE_CFG23: u32 = 0x05c, array(8,0x100), unordered;
        /// Lane local configuration word 24.
        LANE_CFG24: u32 = 0x060, array(8,0x100), unordered;
        /// Lane local configuration word 25.
        LANE_CFG25: u32 = 0x064, array(8,0x100), unordered;
        /// Lane local configuration word 26.
        LANE_CFG26: u32 = 0x068, array(8,0x100), unordered;
        /// Lane local configuration word 27.
        LANE_CFG27: u32 = 0x06c, array(8,0x100), unordered;
        /// Lane local configuration word 34.
        LANE_CFG34: u32 = 0x088, array(8,0x100), unordered;
        /// Lane local configuration word 35.
        LANE_CFG35: u32 = 0x08c, array(8,0x100), unordered;
        /// Lane local configuration word 36.
        LANE_CFG36: u32 = 0x090, array(8,0x100), unordered;
        /// Lane local configuration word 51.
        LANE_CFG51: u32 = 0x0cc, array(8,0x100), unordered;
        /// Lane local configuration word 55.
        LANE_CFG55: u32 = 0x0dc, array(8,0x100), unordered;
        /// Common reset and mode selection.
        CMN_CTRL0: u32 = 0x800, unordered;
        /// Enable mask for clock and active data lanes.
        LANE_ENABLE: u32 = 0x814, unordered;
        /// Common bias enable.
        CMN_CTRL6: u32 = 0x818, unordered;
        /// Common operating configuration.
        CMN_CTRL7: u32 = 0x81c, unordered;
        /// Commit latched IRQ clears with a pulse.
        GLOBAL_IRQ_CMD: u32 = 0x828, unordered;
        /// Per-bank interrupt enable bits.
        IRQ_MASK: u32 = 0x82c, array(11,4), unordered;
        /// Stage W1C status acknowledgements.
        IRQ_CLEAR: u32 = 0x858, array(11,4), unordered;
        /// Latched interrupt bits.
        IRQ_STATUS: u32 = 0x8b0, array(11,4), unordered;
        /// Analogue lane configuration word 0.
        ANA_CFG0: u32 = 0x900, array(8,0x80), unordered;
        /// Analogue lane configuration word 1.
        ANA_CFG1: u32 = 0x904, array(8,0x80), unordered;
        /// Analogue lane configuration word 2.
        ANA_CFG2: u32 = 0x908, array(8,0x80), unordered;
        /// Analogue lane configuration word 3.
        ANA_CFG3: u32 = 0x90c, array(8,0x80), unordered;
        /// Analogue lane configuration word 4.
        ANA_CFG4: u32 = 0x910, array(8,0x80), unordered;
        /// Analogue lane configuration word 5.
        ANA_CFG5: u32 = 0x914, array(8,0x80), unordered;
        /// Analogue lane configuration word 6.
        ANA_CFG6: u32 = 0x918, array(8,0x80), unordered;
        /// Analogue lane configuration word 12.
        ANA_CFG12: u32 = 0x930, array(8,0x80), unordered;
        /// Analogue lane configuration word 13.
        ANA_CFG13: u32 = 0x934, array(8,0x80), unordered;
    }
}

/// Hardware interrupt enables from `csiphy_irq_reg_1_2_5`.
pub const MASK: [u8; 11] = [
    0xff, 0xff, 0xfb, 0xff, 0x7f, 0xff, 0xff, 0xef, 0xff, 0xff, 0xff,
];
/// Dedicated D-PHY clock lane.
pub const CLOCK: u8 = 1 << 7;
/// Data bank 6 becomes the second clock in D-PHY split mode.
pub const SPLIT_CLOCK: u8 = 1 << 6;
