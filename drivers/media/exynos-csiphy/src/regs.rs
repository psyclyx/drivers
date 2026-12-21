//! Per-slice PHY offsets. Linux `phy-exynos-mipi.c` and `zumapro-ispfe.c`.
//! Clock and first data slice have separate origins supplied by the caller.
//! Version 5.1 uses a sparse 0x400-byte stride, later versions 0x100.
hw::regs! {
    /// Clock, data or trio slice.
    pub map SLICE {
        /// Receiver slice enable.
        GNR0: u32 = 0x000, unordered;
        /// General configuration.
        GNR1: u32 = 0x004, unordered;
        /// Analog controls.
        ANA: u32 = 0x008, array(8,4), unordered;
        /// Settle interval and clock source.
        TIME0: u32 = 0x030, unordered;
        /// Receiver timing.
        TIME1: u32 = 0x034, unordered;
        /// Skew calibration enable.
        DESKEW0: u32 = 0x040, unordered;
        /// Skew training pattern control.
        DESKEW4: u32 = 0x050, unordered;
        /// Trio decoder control.
        CRC0: u32 = 0x05c, unordered;
        /// Trio framing.
        CRC1: u32 = 0x064, unordered;
        /// Trio timing.
        CRC2: u32 = 0x068, unordered;
        /// Trio recovery control.
        CDR: u32 = 0x09c, unordered;
    }
}

hw::regs! {
    /// Version 5.1 clock and data offsets.
    pub map LEGACY {
        /// Clock control.
        LEGACY_CLK: u32 = 0x018, unordered;
        /// Skew delay.
        LEGACY_DELAY: u32 = 0x03c, unordered;
        /// Clock settle.
        LEGACY_TIME: u32 = 0x084, unordered;
        /// HS mode.
        LEGACY_MODE: u32 = 0x0ac, unordered;
        /// Data settle.
        LEGACY_SETTLE: u32 = 0x0b0, unordered;
        /// Skew calibration.
        LEGACY_DESKEW: u32 = 0x0e0, unordered;
    }
}

hw::regs! {
    /// Shared analog bias.
    pub map BIAS {
        /// Common trim words.
        BIAS_CTRL: u32 = 0x000, array(3,4), unordered;
        /// D-PHY and C-PHY bias selection.
        BIAS_MODE: u32 = 0x010, unordered;
        /// Version 8 timing and recovery controls.
        BIAS_EXT: u32 = 0x114, array(5,4), unordered;
    }
}

hw::regs! {
    /// Shared bias for the staged three-trio receiver.
    pub map TRIO_BIAS {
        /// Six consecutive configuration words at the caller's bias view.
        TRIO_CTRL: u32 = 0x000, array(6,4), unordered;
    }
}

hw::regs! {
    /// CSIS system register.
    pub map SYSREG {
        /// Active-low receiver resets.
        RESET_N: u32 = 0x000, unordered;
    }
}
