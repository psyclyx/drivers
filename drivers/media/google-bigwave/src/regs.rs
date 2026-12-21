//! Public register definitions from video/gchips/bigo_io.h.
//! The payload aperture is supplied to the caller's codec compiler.
hw::regs! {
    /// Bigwave control, AXI status and register image.
    pub map BIGWAVE {
        /// Product identification.
        BIGO_REG_PRODUCT: u32 = 0x000, unordered;
        /// Codec configuration.
        BIGO_REG_CFG: u32 = 0x004, unordered;
        /// Enable, direction, interrupt and engine status.
        BIGO_REG_STAT: u32 = 0x008;
        /// Bit depth and codec controls.
        FORMAT: u32 = 0x00c, unordered;
        /// Additional codec controls.
        CONTROLS: u32 = 0x010, array(3,4), unordered;
        /// Last AXI read address.
        BIGO_REG_LAST_RD_AXI_ADDR: u32 = 0x01c, unordered;
        /// Last AXI write address.
        BIGO_REG_LAST_WR_AXI_ADDR: u32 = 0x020, unordered;
        /// Private job image and reporting registers.
        PAYLOAD: u32 = 0x024, region, unordered;
    }
}

/// Minimum dword count including the first private image word.
pub const MIN_WORDS: u16 = 10;
/// Dword index of BIGO_REG_STAT in a job image.
pub const STAT: usize = BIGO_REG_STAT.offset / 4;
/// Dword index of the high-bit-depth flag.
pub const DEPTH: usize = FORMAT.offset / 4;
/// First read-only AXI diagnostic word.
pub const AXI: usize = BIGO_REG_LAST_RD_AXI_ADDR.offset / 4;

/// Byte position of a dword in the register image.
#[inline]
pub const fn register(word: u16) -> hw::Reg<u32> {
    BIGO_REG_PRODUCT.at(word as usize, 4)
}
