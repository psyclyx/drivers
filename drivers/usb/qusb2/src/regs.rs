//! QUSB2 v2 layout. Linux `phy-qcom-qusb2.c` (`sdm845_regs_layout`)
//! and `phy-msm-qusb-v2.c` (`enum qusb_phy_reg`, v2 debug bank).

hw::regs! {
    /// Dword offsets in the UTMI and PLL window.
    pub map QUSB2 {
        /// PLL analogue controls.
        PLL_ANALOG_CONTROLS_TWO: u32 = 0x004, unordered;
        /// Clock mode.
        PLL_CMODE: u32 = 0x02c, unordered;
        /// PLL override, reset and mux.
        PLL_CORE_INPUT_OVERRIDE: u32 = 0x0a8, unordered;
        /// Digital timing.
        PLL_DIGITAL_TIMERS_TWO: u32 = 0x0b4, unordered;
        /// PLL lock delay.
        PLL_LOCK_DELAY: u32 = 0x184, unordered;
        /// Clock polarity.
        PLL_CLOCK_INVERTERS: u32 = 0x18c, unordered;
        /// Bias setting.
        PLL_BIAS_CONTROL_1: u32 = 0x194, unordered;
        /// Bias setting with optional bandgap adjustment.
        BIAS_CTRL_2: u32 = 0x198, unordered;
        /// PLL status.
        PLL_COMMON_STATUS_ONE: PllStatus = 0x1a0, unordered;
        /// Active-high power down, clamp.
        PWR_CTRL1: u32 = 0x210, unordered;
        /// Supply control.
        PWR_CTRL2: u32 = 0x214, unordered;
        /// Impedance setting.
        IMP_CTRL1: u32 = 0x220, unordered;
        /// Impedance setting.
        IMP_CTRL2: u32 = 0x224, unordered;
        /// Level-sensitive D+/D− comparators.
        INTR_CTRL: u32 = 0x230, unordered;
        /// Charger detection.
        CHG_CTRL2: u32 = 0x23c, unordered;
        /// Five analogue tune bytes at dword spacing.
        PORT_TUNE1: u32 = 0x240, array(5, 4), unordered;
        /// Auto-resume strobe.
        TEST1: u32 = 0x254, unordered;
        /// Override for dedicated host programming.
        DEBUG_CTRL1: u32 = 0x27c, unordered;
        /// Select the PLL lock signal for STAT5.
        DEBUG_CTRL2: u32 = 0x280, unordered;
        /// Drive D+.
        DEBUG_CTRL3: u32 = 0x284, unordered;
        /// Force UTMI pulldowns.
        DEBUG_CTRL4: u32 = 0x288, unordered;
        /// Selected debug signal.
        STAT5: PllLock = 0x2a0, unordered;
    }
}
hw::bitfield! {
    /// Common PLL status.
    pub struct PllStatus(u32) {
        /// Initial calibration completed.
        CORE_READY_STATUS: [0],
    }
}
hw::bitfield! {
    /// STAT5 when the PLL lock mux is selected.
    pub struct PllLock(u32) {
        /// The PLL is locked.
        VSTATUS_PLL_LOCK_STATUS: [0],
    }
}
/// Size of the QUSB2 v2 window.
pub const SIZE: usize = 0x400;
/// PWR_CTRL1 holds the PHY down.
pub const PWR_CTRL1_POWR_DOWN: u32 = 1;
/// PWR_CTRL1 deasserts the clamp.
pub const CLAMP_N_EN: u32 = 1 << 1;
/// Enable D+ wake.
pub const DPSE_INTR_EN: u32 = 1;
/// Enable D− wake.
pub const DMSE_INTR_EN: u32 = 1 << 1;
/// Select D+ high instead of low.
pub const DPSE_INTR_HIGH_SEL: u32 = 1 << 3;
/// Select D− high instead of low.
pub const DMSE_INTR_HIGH_SEL: u32 = 1 << 4;
/// Enable PLL after reset.
pub const CORE_PLL_EN_FROM_RESET: u32 = 1 << 4;
/// Reset the PLL.
pub const CORE_RESET: u32 = 1 << 5;
/// Select software reset.
pub const CORE_RESET_MUX: u32 = 1 << 6;
/// DEBUG_CTRL4 D+ pulldown.
pub const FORCED_UTMI_DPPULLDOWN: u32 = 1 << 2;
/// DEBUG_CTRL4 D− pulldown.
pub const FORCED_UTMI_DMPULLDOWN: u32 = 1 << 3;
/// DEBUG_CTRL3 pulse drive.
pub const DP_DRIVE: u32 = 0xd1;
/// DEBUG_CTRL2 status mux.
pub const DEBUG_CTRL2_MUX_PLL_LOCK_STATUS: u32 = 4;
/// Writable line detector enables and polarity bits.
pub const WAKE_MASK: u32 = DPSE_INTR_EN | DMSE_INTR_EN | DPSE_INTR_HIGH_SEL | DMSE_INTR_HIGH_SEL;
