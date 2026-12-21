//! Synopsys embedded USB2 configuration.
//! linux: `eusb-con-reg.h`.

hw::regs! {
    /// Synopsys embedded USB2 configuration.
    pub map EUSB {
        /// PHY and UTMI port reset override.
        RST_CTRL: Reset = 0x000, unordered;
        /// Common controls.
        CMN_CTRL: Common = 0x004, unordered;
        /// Charge pump and feedback divider.
        PLLCFG0: Pll0 = 0x008, unordered;
        /// Reference divider and loop parameters.
        PLLCFG1: Pll1 = 0x00c, unordered;
        /// Transmitter tuning.
        TXTUNE: Tx = 0x014, unordered;
        /// Receiver tuning.
        RXTUNE: Rx = 0x018, unordered;
        /// IDDQ test input.
        TESTSE: Test = 0x020, unordered;
    }
}
hw::bitfield! {
    /// PHY and UTMI port reset override.
    pub struct Reset(u32) {
        PHY_RESET: [0],
        PHY_RESET_OVRD_EN: [1],
        UTMI_PORT_RESET: [4],
        UTMI_PORT_RESET_OVRD_EN: [5],
    }
}
hw::bitfield! {
    /// Common controls.
    pub struct Common(u32) {
        PHY_ENABLE: [0],
        REF_FREQ_SEL: [4..7],
        PHY_CFG_RPTR_MODE: [10],
    }
}
hw::bitfield! {
    /// Charge pump and feedback divider.
    pub struct Pll0(u32) {
        PLL_CPBIAS_CNTRL: [0..7],
        PLL_FB_DIV: [8..20],
        PLL_GMP_CNTRL: [20..22],
        PLL_INT_CNTRL: [24..30],
    }
}
hw::bitfield! {
    /// Reference divider and loop parameters.
    pub struct Pll1(u32) {
        PLL_PROP_CNTRL: [0..6],
        PLL_REF_DIV: [8..12],
        PLL_VREF_TUNE: [16..18],
    }
}
hw::bitfield! {
    /// Transmitter tuning.
    pub struct Tx(u32) {
        FSLS_SLEW_RATE: [0],
        FSLS_VREF_TUNE: [1..3],
        FSLS_VREG_BYPASS: [3],
        HS_VREF_TUNE: [4..7],
        HS_XV: [7..9],
        PREEMP: [9..12],
        RES: [12..14],
        RISE: [14..16],
    }
}
hw::bitfield! {
    /// Receiver tuning.
    pub struct Rx(u32) {
        EQ_CTLE: [0..2],
        HS_TERM_EN: [4],
        HS_TUNE: [8..11],
    }
}
hw::bitfield! {
    /// IDDQ test input.
    pub struct Test(u32) {
        TEST_IDDQ: [6],
    }
}
