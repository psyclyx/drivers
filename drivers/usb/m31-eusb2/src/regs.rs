//! Wrapper registers used by the vendor sequences.
//! linux: `phy-msm-m31-eusb2.c` register offsets.

hw::regs! {
    /// Dword offsets in the PHY window.
    pub map M31 {
        /// UTMI sleep.
        UTMI_CTRL0: u32 = 0x3c, unordered;
        /// Power-on reset.
        UTMI_CTRL5: u32 = 0x50, unordered;
        /// Enable, analogue power down and reference selection.
        HS_PHY_CTRL_COMMON0: u32 = 0x54, unordered;
        /// Suspend override.
        HS_PHY_CTRL2: u32 = 0x64, unordered;
        /// Command override.
        CFG0: u32 = 0x94, unordered;
        /// Take the reference selection from `HS_PHY_CTRL_COMMON0`.
        FSEL_SEL: u32 = 0xb8, unordered;
        /// PLL lock time.
        XCFGI_7_0: u32 = 0x15c, unordered;
        /// High-speed transmitter slew.
        XCFGI_31_24: u32 = 0x168, unordered;
        /// Transmitter tuning.
        XCFGI_39_32: u32 = 0x16c, unordered;
        /// Transmitter tuning.
        XCFGI_71_64: u32 = 0x17c, unordered;
        /// SE0 timeout.
        XCFGI_159_152: u32 = 0x1a8, unordered;
    }
}
/// Size of the PHY window in the device tree.
pub const SIZE: usize = 0x29c;
/// `UTMI_CTRL0`: not asleep.
pub const SLEEPM: u32 = 1;
/// `UTMI_CTRL5`: hold the PHY in power-on reset.
pub const POR: u32 = 1 << 1;
/// `HS_PHY_CTRL_COMMON0`: enable the PHY.
pub const PHY_ENABLE: u32 = 1;
/// `HS_PHY_CTRL_COMMON0`: take `SIDDQ` from this register.
pub const SIDDQ_SEL: u32 = 1 << 1;
/// `HS_PHY_CTRL_COMMON0`: power down the analogue blocks.
pub const SIDDQ: u32 = 1 << 2;
/// `HS_PHY_CTRL_COMMON0`: reference rate.
pub const FSEL: u32 = 7 << 4;
/// `HS_PHY_CTRL2`: not suspended.
pub const USB2_SUSPEND_N: u32 = 1 << 2;
/// `HS_PHY_CTRL2`: take `USB2_SUSPEND_N` from this register.
pub const USB2_SUSPEND_N_SEL: u32 = 1 << 3;
/// `CFG0`: override the controller's commands.
pub const CMN_CTRL_OVERRIDE_EN: u32 = 1 << 1;
/// `FSEL_SEL`: use the register's reference selection.
pub const FSEL_FROM_REGISTER: u32 = 1;
/// `XCFGI_159_152`: reset the state machine after a long SE0.
pub const SE0_TIMEOUT_EN: u32 = 1 << 7;
