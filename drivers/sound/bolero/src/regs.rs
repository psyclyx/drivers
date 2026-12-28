//! Logical offsets from bolero-cdc-registers.h. TX, RX and VA
//! are separate AHB mappings. Each byte is read or written as a dword.
hw::regs! {
    /// Digital codec registers.
    pub map BOLERO {
        /// Transmit master clock.
        TX_CLK_RST_CTRL_MCLK_CONTROL: u32 = 0x0000, unordered;
        /// Transmit frame counter.
        TX_CLK_RST_CTRL_FS_CNT_CONTROL: u32 = 0x0004, unordered;
        /// Transmit SoundWire host clock and reset.
        TX_CLK_RST_CTRL_SWR_CONTROL: u32 = 0x0008, unordered;
        /// Transmit SoundWire and button current routing.
        TX_TOP_CSR_SWR_CTRL: u32 = 0x0088, unordered;
        /// Transmit clock frequency selector.
        TX_TOP_CSR_FREQ_MCLK: u32 = 0x0090, unordered;
        /// SoundWire microphone dividers two through five.
        TX_TOP_CSR_SWR_MIC2_CTL: u32 = 0x00c0, array(4,4), unordered;
        /// SoundWire microphone dividers zero and one.
        TX_TOP_CSR_SWR_MIC0_CTL: u32 = 0x00d0, array(2,4), unordered;
        /// Microphone selection.
        TX_INP_MUX_ADC_MUX0_CFG0: u32 = 0x0100, array(8,8), unordered;
        /// Decimator input mode.
        TX_INP_MUX_ADC_MUX0_CFG1: u32 = 0x0104, array(8,8), unordered;
        /// Decimator rate, mute and enable.
        TX0_TX_PATH_CTL: u32 = 0x0400, array(8,0x80), unordered;
        /// High pass, mode and input type.
        TX0_TX_PATH_CFG0: u32 = 0x0404, array(8,0x80), unordered;
        /// Decimator gain.
        TX0_TX_VOL_CTL: u32 = 0x040c, array(8,0x80), unordered;
        /// High pass sequencing.
        TX0_TX_PATH_SEC2: u32 = 0x0418, array(8,0x80), unordered;
        /// Button current control.
        TX0_TX_PATH_SEC7: u32 = 0x042c, unordered;
        /// Compander coefficient low byte.
        RX_TOP_HPHL_COMP_WR_LSB: u32 = 0x1020, array(2,0x14), unordered;
        /// Compander coefficient high byte.
        RX_TOP_HPHL_COMP_WR_MSB: u32 = 0x1024, array(2,0x14), unordered;
        /// Compander look-up bypass.
        RX_TOP_HPHL_COMP_LUT: u32 = 0x1028, array(2,0x14), unordered;
        /// Receive master clock.
        RX_CLK_RST_CTRL_MCLK_CONTROL: u32 = 0x1100, unordered;
        /// Receive frame counter.
        RX_CLK_RST_CTRL_FS_CNT_CONTROL: u32 = 0x1104, unordered;
        /// Receive SoundWire host clock and reset.
        RX_CLK_RST_CTRL_SWR_CONTROL: u32 = 0x1108, unordered;
        /// Soft clip clock.
        RX_SOFTCLIP_CRC: u32 = 0x1140, unordered;
        /// Soft clip enable.
        RX_SOFTCLIP_SOFTCLIP_CTRL: u32 = 0x1144, unordered;
        /// Interpolator sources zero and one.
        RX_INP_MUX_RX_INT0_CFG0: u32 = 0x1180, array(3,8), unordered;
        /// Interpolator source two and mix.
        RX_INP_MUX_RX_INT0_CFG1: u32 = 0x1184, array(3,8), unordered;
        /// Echo source mux.
        RX_INP_MUX_RX_MIX_CFG4: u32 = 0x1198, array(2,4), unordered;
        /// Sidetone source.
        RX_INP_MUX_SIDETONE_SRC_CFG0: u32 = 0x11a0, unordered;
        /// Class H clock.
        RX_CLSH_CRC: u32 = 0x1200, unordered;
        /// Class H decay.
        RX_CLSH_DECAY_CTRL: u32 = 0x1208, unordered;
        /// Headphone PA voltage.
        RX_CLSH_HPH_V_PA: u32 = 0x120c, unordered;
        /// Class H coefficient high byte.
        RX_CLSH_K1_MSB: u32 = 0x121c, unordered;
        /// Class H coefficient low byte.
        RX_CLSH_K1_LSB: u32 = 0x1220, unordered;
        /// Battery limiter clock.
        RX_BCL_VBAT_PATH_CTL: u32 = 0x1280, unordered;
        /// Battery limiter control.
        RX_BCL_VBAT_CFG: u32 = 0x1284, unordered;
        /// Limiter gain updates.
        RX_BCL_VBAT_BCL_GAIN_UPD1: u32 = 0x12dc, array(9,4), unordered;
        /// Battery current limiter decoder.
        RX_BCL_VBAT_DECODE_CTL1: u32 = 0x130c, unordered;
        /// Battery current limiter PMIC settings.
        RX_BCL_VBAT_DECODE_CFG1: u32 = 0x1314, array(4,4), unordered;
        /// Interpolator rate and clock.
        RX_RX0_RX_PATH_CTL: u32 = 0x1400, array(3,0x80), unordered;
        /// Interpolator path.
        RX_RX0_RX_PATH_CFG0: u32 = 0x1404, array(3,0x80), unordered;
        /// Interpolator path options.
        RX_RX0_RX_PATH_CFG1: u32 = 0x1408, array(3,0x80), unordered;
        /// Interpolator path routing.
        RX_RX0_RX_PATH_CFG2: u32 = 0x140c, array(3,0x80), unordered;
        /// Interpolator defaults.
        RX_RX0_RX_PATH_CFG3: u32 = 0x1410, array(3,0x80), unordered;
        /// Interpolator volume.
        RX_RX0_RX_VOL_CTL: u32 = 0x1414, array(3,0x80), unordered;
        /// Mix sample rate and clock.
        RX_RX0_RX_PATH_MIX_CTL: u32 = 0x1418, array(3,0x80), unordered;
        /// Mix path options.
        RX_RX0_RX_PATH_MIX_CFG: u32 = 0x141c, array(3,0x80), unordered;
        /// Mix volume.
        RX_RX0_RX_VOL_MIX_CTL: u32 = 0x1420, array(3,0x80), unordered;
        /// Headphone impedance trim.
        RX_RX0_RX_PATH_SEC1: u32 = 0x1424, array(2,0x80), unordered;
        /// Headphone harmonic correction.
        RX_RX0_RX_PATH_SEC3: u32 = 0x142c, array(2,0x80), unordered;
        /// Headphone path defaults.
        RX_RX0_RX_PATH_SEC7: u32 = 0x1434, array(2,0x80), unordered;
        /// Headphone delta sigma enable.
        RX_RX0_RX_PATH_DSM_CTL: u32 = 0x1440, array(2,0x80), unordered;
        /// Auxiliary path defaults.
        RX_RX2_RX_PATH_SEC7: u32 = 0x1540, unordered;
        /// Auxiliary delta sigma enable.
        RX_RX2_RX_PATH_DSM_CTL: u32 = 0x154c, unordered;
        /// Idle detection channels.
        RX_IDLE_DETECT_PATH_CTL: u32 = 0x1780, unordered;
        /// Idle detection threshold.
        RX_IDLE_DETECT_CFG3: u32 = 0x1790, unordered;
        /// Compander enable and reset.
        RX_COMPANDER0_CTL0: u32 = 0x1800, array(2,0x40), unordered;
        /// Compander delay.
        RX_COMPANDER0_CTL7: u32 = 0x181c, array(2,0x40), unordered;
        /// Sidetone filter clock.
        RX_SIDETONE_IIR0_IIR_PATH_CTL: u32 = 0x1a00, array(2,0x80), unordered;
        /// First filter input gain.
        RX_SIDETONE_IIR0_IIR_GAIN_B1_CTL: u32 = 0x1a04, array(4,4), unordered;
        /// Enabled bands.
        RX_SIDETONE_IIR0_IIR_CTL: u32 = 0x1a24, array(2,0x80), unordered;
        /// Coefficient address.
        RX_SIDETONE_IIR0_IIR_COEF_B1_CTL: u32 = 0x1a2c, array(2,0x80), unordered;
        /// Coefficient data.
        RX_SIDETONE_IIR0_IIR_COEF_B2_CTL: u32 = 0x1a30, array(2,0x80), unordered;
        /// Second filter input gain.
        RX_SIDETONE_IIR1_IIR_GAIN_B1_CTL: u32 = 0x1a84, array(4,4), unordered;
        /// Four inputs per sidetone filter.
        RX_IIR_INP_MUX_IIR0_MIX_CFG0: u32 = 0x1b00, array(8,4), unordered;
        /// Sidetone sample rate converter clock.
        RX_SIDETONE_SRC0_ST_SRC_PATH_CTL: u32 = 0x1b40, array(2,0x10), unordered;
        /// Echo reference path.
        RX_EC_REF_HQ0_EC_REF_HQ_PATH_CTL: u32 = 0x1c00, array(3,0x40), unordered;
        /// Echo reference rate.
        RX_EC_REF_HQ0_EC_REF_HQ_CFG0: u32 = 0x1c04, array(3,0x40), unordered;
        /// VA master clock.
        VA_CLK_RST_CTRL_MCLK_CONTROL: u32 = 0x3000, unordered;
        /// Shared frame generator.
        VA_CLK_RST_CTRL_FS_CNT_CONTROL: u32 = 0x3004, unordered;
        /// VA SoundWire host clock and reset.
        VA_CLK_RST_CTRL_SWR_CONTROL: u32 = 0x3008, unordered;
        /// Frame sync broadcast.
        VA_TOP_CSR_TOP_CFG0: u32 = 0x3080, unordered;
        /// Shared digital microphone clock pairs.
        VA_TOP_CSR_DMIC0_CTL: u32 = 0x3084, array(4,4), unordered;
        /// Digital microphone clock switch.
        VA_TOP_CSR_DMIC_CFG: u32 = 0x3094, unordered;
        /// Codec identification.
        VA_TOP_CSR_CORE_ID_0: u32 = 0x30c0, array(4,4), unordered;
        /// SoundWire microphone dividers.
        VA_TOP_CSR_SWR_MIC_CTL0: u32 = 0x30d0, array(3,4), unordered;
        /// VA SoundWire and button current routing.
        VA_TOP_CSR_SWR_CTRL: u32 = 0x30dc, unordered;
        /// VA microphone selection.
        VA_INP_MUX_ADC_MUX0_CFG0: u32 = 0x3100, array(8,8), unordered;
        /// VA input mode.
        VA_INP_MUX_ADC_MUX0_CFG1: u32 = 0x3104, array(8,8), unordered;
        /// VA decimator rate, mute and enable.
        VA_TX0_TX_PATH_CTL: u32 = 0x3400, array(8,0x80), unordered;
        /// VA high pass, mode and input type.
        VA_TX0_TX_PATH_CFG0: u32 = 0x3404, array(8,0x80), unordered;
        /// VA decimator gain.
        VA_TX0_TX_VOL_CTL: u32 = 0x340c, array(8,0x80), unordered;
        /// VA high pass sequencing.
        VA_TX0_TX_PATH_SEC2: u32 = 0x3418, array(8,0x80), unordered;
    }
}

hw::regs! {
    /// Registers that only codec 2.8 has, or keeps elsewhere.
    /// linux: lpass-cdc-registers.h.
    pub map LPASS_CDC {
        /// Bypass of the voice activity detector of a decimator.
        TX0_TX_PATH_CFG2: u32 = 0x0430, array(8,0x80), unordered;
        /// Adaptive block of a decimator, by dword.
        TX_ADPT0_ADPT_CTRL: u32 = 0x0800, array(0x100,4), unordered;
        /// Receive SoundWire data format.
        RX_TOP_SWR_CTRL: u32 = 0x1008, unordered;
        /// Second interpolator, by dword.
        RX_RX1_RX_PATH: u32 = 0x14c0, array(20,4), unordered;
        /// Third interpolator, by dword.
        RX_RX2_RX_PATH: u32 = 0x1580, array(20,4), unordered;
        /// Battery current decoder clock, path and request.
        RX_CB_DECODE_CB_DECODE_CTL1: u32 = 0x1600, array(3,4), unordered;
        /// First compander zone.
        RX_COMPANDER0_CTL10: u32 = 0x1828, array(9,4), unordered;
        /// Second compander, by dword.
        RX_COMPANDER1: u32 = 0x1860, array(20,4), unordered;
    }
}

hw::regs! {
    /// Clock registers of the second speaker macro, in its own window.
    pub map WSA2 {
        /// Master clock.
        WSA2_CLK_RST_CTRL_MCLK_CONTROL: u32 = 0x00, unordered;
        /// Frame counter.
        WSA2_CLK_RST_CTRL_FS_CNT_CONTROL: u32 = 0x04, unordered;
        /// SoundWire host clock and reset.
        WSA2_CLK_RST_CTRL_SWR_CONTROL: u32 = 0x08, unordered;
        /// Clock frequency selector.
        WSA2_TOP_FREQ_MCLK: u32 = 0x88, unordered;
    }
}

hw::regs! {
    /// Receive clock source mux.
    pub map MUX {
        /// Select receive core clock.
        RX_MCLK_MODE_MUXSEL: u32 = 0, unordered;
    }
}

/// Path stride for decimators and filters, and for interpolators before 2.8.
pub const PATH: usize = 0x80;
/// Dbg PDM rate controls of the adaptive block, from its control.
pub(crate) const ADAPT_PDM: usize = 0x34;
/// Logical start of the RX register map.
pub const RX_BASE: usize = 0x1000;
/// Logical start of the VA register map.
pub const VA_BASE: usize = 0x3000;
