//! Synopsys USB and DisplayPort combo PHY.
//! linux: `snps-usbdp-con-reg.h` and `cal_9865/regs-usbdpphy_ctrl.h`.

hw::regs! {
    /// Synopsys USB and DisplayPort combo PHY.
    pub map COMBO {
        /// Reset overrides for PHY and PIPE.
        PHY_RST_CTRL: Reset = 0x000, unordered;
        /// Parallel CR port address, clock and acknowledge.
        PHY_CR_PARA_CON0: Cr = 0x004, unordered;
        /// CR read strobe and latched data.
        PHY_CR_PARA_CON1: CrRead = 0x008, unordered;
        /// CR write strobe and data.
        PHY_CR_PARA_CON2: CrWrite = 0x00c, unordered;
        /// Common analogue power and USB MPLL spread spectrum.
        PHY_CONFIG0: Common = 0x100, unordered;
        /// Test power-down.
        PHY_CONFIG2: Test = 0x108, unordered;
        /// SRAM boot controls and readiness.
        PHY_SRAM_CON: Sram = 0x110, unordered;
        /// Type-C orientation inversion.
        TCA_CONFIG: Orientation = 0x16c, unordered;
        /// DisplayPort AUX transceiver.
        DP_AUX_CONFIG0: Aux = 0x200, unordered;
        /// MPLL-B charge pump.
        DP_CONFIG1: Charge = 0x208, unordered;
        /// MPLL-B output dividers and fractional control.
        DP_CONFIG2: Divider = 0x20c, unordered;
        /// MPLL-B fractional quotient and remainder.
        DP_CONFIG3: Fraction = 0x210, unordered;
        /// MPLL-B output rate control.
        DP_CONFIG4: Oscillator = 0x214, unordered;
        /// Spread-spectrum peak.
        DP_CONFIG5: u32 = 0x218, unordered;
        /// Spread-spectrum step size.
        DP_CONFIG6: u32 = 0x21c, unordered;
        /// Lane clock and reference control.
        DP_CONFIG7: Clock = 0x220, unordered;
        /// Main tap per lane, six bits per byte.
        DP_CONFIG8: u32 = 0x224, unordered;
        /// Post-cursor tap per lane.
        DP_CONFIG9: u32 = 0x228, unordered;
        /// Pre-cursor tap per lane.
        DP_CONFIG10: u32 = 0x22c, unordered;
        /// Two-bit power state per lane.
        DP_CONFIG11: Power = 0x230, unordered;
        /// TX update handshakes and MPLL enables.
        DP_CONFIG12: Lanes = 0x234, unordered;
        /// TX enable and reset.
        DP_CONFIG13: Tx = 0x238, unordered;
        /// AC coupling and DCC bypass.
        DP_CONFIG17: Dcc = 0x248, unordered;
        /// DP Alt Mode handshake.
        DP_CONFIG19: Alt = 0x250, unordered;
    }
}
hw::bitfield! {
    /// Reset overrides for PHY and PIPE.
    pub struct Reset(u32) {
        PHY_RESET: [0],
        PHY_RESET_OVRD_EN: [1],
        PIPE_LANE0_RESET_N: [4],
        PIPE_LANE0_RESET_N_OVRD_EN: [5],
    }
}
hw::bitfield! {
    /// Parallel CR port address, clock and acknowledge.
    pub struct Cr(u32) {
        SEL: [0],
        ACK: [4],
        CLK: [8],
        ADDR: [16..32],
    }
}
hw::bitfield! {
    /// CR read strobe and latched data.
    pub struct CrRead(u32) {
        EN: [0],
        DATA: [16..32],
    }
}
hw::bitfield! {
    /// CR write strobe and data.
    pub struct CrWrite(u32) {
        EN: [0],
        DATA: [16..32],
    }
}
hw::bitfield! {
    /// Common analogue power and USB MPLL spread spectrum.
    pub struct Common(u32) {
        ANA_PWR_EN: [1],
        SS_MPLLA_SSC_EN: [21],
    }
}
hw::bitfield! {
    /// Test power-down.
    pub struct Test(u32) {
        PHY_TEST_POWERDOWN: [24],
    }
}
hw::bitfield! {
    /// SRAM boot controls and readiness.
    pub struct Sram(u32) {
        BYPASS: [0],
        EXT_LD_DONE: [1],
        INIT_DONE: [2],
    }
}
hw::bitfield! {
    /// Type-C orientation inversion.
    pub struct Orientation(u32) {
        TYPEC_FLIP_INVERT: [2],
    }
}
hw::bitfield! {
    /// DisplayPort AUX transceiver.
    pub struct Aux(u32) {
        PWDNB: [9],
    }
}
hw::bitfield! {
    /// MPLL-B charge pump.
    pub struct Charge(u32) {
        INT: [0..7],
        INT_GS: [8..15],
        PROP: [16..23],
        PROP_GS: [24..31],
    }
}
hw::bitfield! {
    /// MPLL-B output dividers and fractional control.
    pub struct Divider(u32) {
        DIV5_CLK_EN: [0],
        UPDATE: [14],
        FRACN_EN: [15],
        DEN: [16..32],
    }
}
hw::bitfield! {
    /// MPLL-B fractional quotient and remainder.
    pub struct Fraction(u32) {
        QUOT: [0..16],
        REM: [16..32],
    }
}
hw::bitfield! {
    /// MPLL-B output rate control.
    pub struct Oscillator(u32) {
        FREQ_VCO: [0..2],
        MULTIPLIER: [4..16],
        PMIX_EN: [16],
        SSC_EN: [17],
    }
}
hw::bitfield! {
    /// Lane clock and reference control.
    pub struct Clock(u32) {
        TX_CLK_DIV: [1..4],
        V2I: [4..6],
        REF_CLK_EN: [8],
    }
}
hw::bitfield! {
    /// Two-bit power state per lane.
    pub struct Power(u32) {
        TX_PSTATE: [4..12],
    }
}
hw::bitfield! {
    /// TX update handshakes and MPLL enables.
    pub struct Lanes(u32) {
        TX_WIDTH: [0..8],
        TX_MPLL_EN: [8..12],
        TX_REQ: [12..16],
        TX_ACK: [16..20],
    }
}
hw::bitfield! {
    /// TX enable and reset.
    pub struct Tx(u32) {
        DISABLE: [0..4],
        RESET: [4..8],
    }
}
hw::bitfield! {
    /// AC coupling and DCC bypass.
    pub struct Dcc(u32) {
        BYPASS: [0..4],
    }
}
hw::bitfield! {
    /// DP Alt Mode handshake.
    pub struct Alt(u32) {
        DPALT_DISABLE: [0],
        DPALT_DISABLE_ACK: [1],
        DPALT_DP4: [2],
    }
}
