//! linux: drivers/regulator/refgen.c.
hw::regs! {
    /// Reference generator registers.
    pub map REFGEN {
        /// Analog bias.
        REFGEN_REG_BIAS_EN: u32 = 0x08, unordered;
        /// Bandgap control.
        REFGEN_REG_BG_CTRL: u32 = 0x14, unordered;
        /// Kona power control.
        REFGEN_REG_PWRDWN_CTRL5: u32 = 0x80, unordered;
    }
}
/// Bias field.
pub const REFGEN_BIAS_EN_MASK: u32 = 7;
/// Bias on.
pub const REFGEN_BIAS_EN_ENABLE: u32 = 7;
/// Bias off.
pub const REFGEN_BIAS_EN_DISABLE: u32 = 6;
/// Bandgap field.
pub const REFGEN_BG_CTRL_MASK: u32 = 6;
/// Bandgap on.
pub const REFGEN_BG_CTRL_ENABLE: u32 = 6;
/// Bandgap off.
pub const REFGEN_BG_CTRL_DISABLE: u32 = 4;
/// Kona reference output.
pub const REFGEN_PWRDWN_CTRL5_MASK: u32 = 1;
