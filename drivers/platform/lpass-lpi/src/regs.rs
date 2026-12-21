//! LPASS pin controller register fields.
//! linux: drivers/pinctrl/qcom/pinctrl-lpass-lpi.h.
hw::regs! {
    /// LPASS TLMM slots.
    pub map LPI {
        /// Multiplexer, pull-up, drive, output enable and optional slew.
        GPIO_CFG: u32 = 0, array(32,0x1000), unordered;
        /// Physical input and output latch.
        GPIO_VALUE: u32 = 4, array(32,0x1000), unordered;
    }
}

hw::regs! {
    /// Separate shared or dedicated slew registers.
    pub map AUX {
        /// Two-bit slew controls.
        SLEW: u32 = 0, array(1024,4), unordered;
    }
}

hw::bitfield! {
    /// LPI_GPIO_CFG_REG.
    pub struct Control(u32) {
        /// Bias.
        PULL: [0..2],
        /// Function selector.
        FUNCTION: [2..6],
        /// Two-milliamp steps minus one.
        OUT_STRENGTH: [6..9],
        /// Enable output driver.
        OE: [9..10],
    }
}

hw::bitfield! {
    /// LPI_GPIO_VALUE_REG.
    pub struct Value(u32) {
        /// Sampled pin.
        INPUT: [0..1],
        /// Output latch.
        OUTPUT: [1..2],
    }
}

/// Number of addressable pad slots.
pub const PADS: usize = 32;
/// Pad register stride in bytes.
pub const STRIDE: usize = 0x1000;
/// Auxiliary window in bytes, based at the first slew word.
pub const SLEW_BYTES: usize = 0x1000;
