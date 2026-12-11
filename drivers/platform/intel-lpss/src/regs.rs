//! The Intel LPSS private register block (`drivers/mfd/intel-lpss.c`), at
//! BAR 0 offset [`LPSS_PRIV_OFFSET`], with Linux's names. Offsets are from
//! the start of the block, as Linux's `lpss->priv` mapping sees them.
//!
//! The block has no DMA of its own (the iDMA 64 engine at
//! [`LPSS_IDMA64_OFFSET`] is a separate device), so no register publishes
//! memory: every row is `unordered`.

use hw::bitfield;

/// `LPSS_DEV_OFFSET`: the host controller's registers (DesignWare I2C,
/// DesignWare 8250 UART, PXA2xx SPI).
pub const LPSS_DEV_OFFSET: usize = 0x000;
/// `LPSS_DEV_SIZE`.
pub const LPSS_DEV_SIZE: usize = 0x200;
/// `LPSS_PRIV_OFFSET`: this block.
pub const LPSS_PRIV_OFFSET: usize = 0x200;
/// `LPSS_PRIV_SIZE`.
pub const LPSS_PRIV_SIZE: usize = 0x100;
/// `LPSS_PRIV_REG_COUNT`: the dwords saved across suspend.
pub const LPSS_PRIV_REG_COUNT: usize = LPSS_PRIV_SIZE / 4;
/// `LPSS_IDMA64_OFFSET`: the iDMA 64 DMA engine's registers.
pub const LPSS_IDMA64_OFFSET: usize = 0x800;
/// `LPSS_IDMA64_SIZE`.
pub const LPSS_IDMA64_SIZE: usize = 0x800;

hw::regs! {
    /// The LPSS private block (`lpss->priv`, 256 bytes).
    pub map LPSS_PRIV {
        /// The fractional clock divider `intel_lpss_register_clock_divider`
        /// registers at offset 0 (Linux names its gates `<dev>-enable`,
        /// `<dev>-div`, `<dev>-update`; `8250_lpss.c` calls the same layout
        /// `BYT_PRV_CLK`).
        LPSS_PRIV_CLOCK_PARAMS: ClockParams = 0x00, unordered;
        /// `LPSS_PRIV_RESETS`: the function and iDMA reset lines (0 = in reset).
        LPSS_PRIV_RESETS: Resets = 0x04, unordered;
        /// `LPSS_PRIV_ACTIVELTR`: latency tolerance while active.
        LPSS_PRIV_ACTIVELTR: Ltr = 0x10, unordered;
        /// `LPSS_PRIV_IDLELTR`: latency tolerance while idle.
        LPSS_PRIV_IDLELTR: Ltr = 0x14, unordered;
        /// `LPSS_PRIV_SSP_REG`: the SPI function's DMA glue.
        LPSS_PRIV_SSP_REG: SspReg = 0x20, unordered;
        /// `LPSS_PRIV_REMAP_ADDR`: the BAR's bus address, low half
        /// (`lo_hi_writeq`).
        LPSS_PRIV_REMAP_ADDR: u32 = 0x40, unordered;
        /// The high half of `LPSS_PRIV_REMAP_ADDR`.
        LPSS_PRIV_REMAP_ADDR_HI: u32 = 0x44, unordered;
        /// `LPSS_PRIV_CAPS`: which function sits here, whether it has iDMA.
        LPSS_PRIV_CAPS: Caps = 0xfc, unordered;
    }
}

bitfield! {
    /// The clock divider: `output = input * M / N` while `CLK_EN`; the
    /// new M/N take effect when `CLK_UPDATE` is written
    /// (`clk_register_fractional_divider(.., 1, 15, 16, 15, ..)` between
    /// the gates on bits 0 and 31).
    pub struct ClockParams(u32) {
        /// The `-enable` gate: the clock runs.
        CLK_EN: [0],
        /// M, the numerator (`mshift` 1, `mwidth` 15).
        M_VAL: [1..16],
        /// N, the denominator (`nshift` 16, `nwidth` 15).
        N_VAL: [16..31],
        /// The `-update` gate: latch M and N.
        CLK_UPDATE: [31],
    }
}

bitfield! {
    /// `LPSS_PRIV_RESETS`.
    pub struct Resets(u32) {
        /// `LPSS_PRIV_RESETS_FUNC`: the host controller out of reset (both bits).
        FUNC: [0..2],
        /// `LPSS_PRIV_RESETS_IDMA`: the iDMA engine out of reset.
        IDMA: [2],
    }
}

/// `LPSS_PRIV_RESETS_FUNC` (field value: both bits).
pub const LPSS_PRIV_RESETS_FUNC: u32 = 0x3;
/// `LPSS_PRIV_RESETS_IDMA` (the register bit).
pub const LPSS_PRIV_RESETS_IDMA: u32 = 1 << 2;

bitfield! {
    /// `LPSS_PRIV_ACTIVELTR` / `LPSS_PRIV_IDLELTR`: a PCIe-style latency
    /// tolerance report.
    pub struct Ltr(u32) {
        /// `LPSS_PRIV_LTR_VALUE_MASK`.
        VALUE: [0..10],
        /// `LPSS_PRIV_LTR_SCALE_MASK`: 2 = 1 µs units, 3 = 32 µs units.
        SCALE: [10..12],
        /// `LPSS_PRIV_LTR_REQ`: the requirement is reported.
        REQ: [15],
    }
}

/// `LPSS_PRIV_LTR_REQ`.
pub const LPSS_PRIV_LTR_REQ: u32 = 1 << 15;
/// `LPSS_PRIV_LTR_SCALE_MASK`.
pub const LPSS_PRIV_LTR_SCALE_MASK: u32 = 0b11 << 10;
/// `LPSS_PRIV_LTR_SCALE_1US`.
pub const LPSS_PRIV_LTR_SCALE_1US: u32 = 2 << 10;
/// `LPSS_PRIV_LTR_SCALE_32US`.
pub const LPSS_PRIV_LTR_SCALE_32US: u32 = 3 << 10;
/// `LPSS_PRIV_LTR_VALUE_MASK`.
pub const LPSS_PRIV_LTR_VALUE_MASK: u32 = 0x3ff;

bitfield! {
    /// `LPSS_PRIV_SSP_REG`.
    pub struct SspReg(u32) {
        /// `LPSS_PRIV_SSP_REG_DIS_DMA_FIN`: re-enable SPI multiblock DMA.
        DIS_DMA_FIN: [0],
    }
}

bitfield! {
    /// `LPSS_PRIV_CAPS`.
    pub struct Caps(u32) {
        /// `LPSS_PRIV_CAPS_TYPE_MASK`: `enum intel_lpss_dev_type`.
        TYPE: [4..8],
        /// `LPSS_PRIV_CAPS_NO_IDMA`: no iDMA engine.
        NO_IDMA: [8],
    }
}
