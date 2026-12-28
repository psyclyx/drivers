//! linux: audio-kernel/asoc/codecs/wcd939x/wcd939x-registers.h.
//! Byte registers carried on the transmit SoundWire control link.
hw::regs! {
    /// Codec analog, digital and receive path registers.
    pub map WCD939X {
        /// Analog bias and bandgap startup.
        BIAS: u8 = 0x3001, unordered;
        /// Receiver, buck and flyback power.
        RX_SUPPLIES: u8 = 0x3008, unordered;
        /// Headphone amplifiers and mode.
        HPH: u8 = 0x3009, unordered;
        /// Earpiece enable.
        EAR: u8 = 0x300a, unordered;
        /// Earpiece gain and compander bypass.
        EAR_COMPANDER_CTL: u8 = 0x300b, unordered;
        /// Analog converter gains and high-pass startup.
        TX_CH1: u8 = 0x300e, array(4,1), unordered;
        /// Mechanical detection of the headset block.
        MBHC_MECH: u8 = 0x3014, unordered;
        /// Electrical detection and comparator.
        MBHC_ELECT: u8 = 0x3015, unordered;
        /// Headset comparator results.
        MBHC_RESULT_3: u8 = 0x3019, unordered;
        /// Headset button thresholds.
        MBHC_BTN0: u8 = 0x301a, array(8,1), unordered;
        /// Microphone bias supplies one to three.
        MICB1: u8 = 0x3022, unordered;
        /// Second microphone bias.
        MICB2: u8 = 0x3023, unordered;
        /// Second microphone bias ramp.
        MICB2_RAMP: u8 = 0x3024, unordered;
        /// Third microphone bias.
        MICB3: u8 = 0x3025, unordered;
        /// Fourth microphone bias.
        MICB4: u8 = 0x3026, unordered;
        /// Headset detector pull-up.
        ZDET_BIAS_CTL: u8 = 0x3059, unordered;
        /// Microphone bias noise filters.
        MICB1_TEST_CTL_1: u8 = 0x306b, array(4,3), unordered;
        /// Microphone bias regulator currents.
        MICB1_TEST_CTL_2: u8 = 0x306c, array(4,3), unordered;
        /// Second front end clock reset.
        TEST_BLK_EN2: u8 = 0x308f, unordered;
        /// Class H mode tuning.
        CLASSH_MODE_2: u8 = 0x3098, unordered;
        /// Class H current control.
        CLASSH_MODE_3: u8 = 0x3099, unordered;
        /// Negative supply ramp.
        VNEG_CTRL_1: u8 = 0x30a5, unordered;
        /// Negative supply trim and current limit.
        VNEG_CTRL_4: u8 = 0x30a8, unordered;
        /// Negative supply current trim.
        VNEGDAC_CTRL_2: u8 = 0x30af, unordered;
        /// Headphone bias.
        RX_BIAS_HPH_LOWPOWER: u8 = 0x30bf, unordered;
        /// Flyback buffer currents.
        RX_BIAS_FLYB_BUFF: u8 = 0x30c7, unordered;
        /// Headphone overcurrent protection.
        HPH_OCP_CTL: u8 = 0x30ce, unordered;
        /// Headphone quiescent current.
        HPH_PA_CTL1: u8 = 0x30d1, unordered;
        /// Headphone pull-downs.
        PA_CTL2: u8 = 0x30d2, unordered;
        /// Headphone gain source, left then right.
        HPH_L_EN: u8 = 0x30d3, array(2,3), unordered;
        /// Headphone converter chopper clock.
        RDAC_CLK_CTL1: u8 = 0x30d9, unordered;
        /// Reference buffer currents.
        REFBUFF_UHQA_CTL: u8 = 0x30dd, unordered;
        /// Reference filter bypass.
        REFBUFF_LP_CTL: u8 = 0x30de, unordered;
        /// Headphone surge protection.
        SURGE_EN: u8 = 0x30e2, unordered;
        /// Earpiece converter clock edge.
        EAR_DAC_CON: u8 = 0x30ec, unordered;
        /// Amplifier status, also the revision 1 stepping.
        STATUS_REG_1: u8 = 0x30ef, unordered;
        /// Headset clock, converter and button debounce.
        CTL_1: u8 = 0x3120, unordered;
        /// Headset converter input and comparator reference.
        CTL_2: u8 = 0x3121, unordered;
        /// Plug debounce.
        PLUG_DETECT_CTL: u8 = 0x3122, unordered;
        /// Headset converter status.
        FSM_STATUS: u8 = 0x3125, unordered;
        /// Headset converter sample.
        ADC_RESULT: u8 = 0x3126, unordered;
        /// Inputs of converters one and two, then three and four.
        TX_CH12_MUX: u8 = 0x3127, array(2,1), unordered;
        /// Headphone analog gain, left then right.
        PA_GAIN_CTL_L: u8 = 0x3133, array(2,3), unordered;
        /// Headphone current override.
        PA_MISC2: u8 = 0x3138, unordered;
        /// Headphone amplifier timing.
        HPH_TIMER1: u8 = 0x313a, unordered;
        /// Distortion trim, left then right.
        RDAC_HD2_CTL_L: u8 = 0x3140, array(2,1), unordered;
        /// Headphone converter bias.
        RDAC_BIAS_LOHIFI: u8 = 0x3145, unordered;
        /// Pull-up current of the plug contact.
        MECH_DET_CURRENT: u8 = 0x31b1, unordered;
        /// Front end currents, main stage.
        TXFE_ICTRL_STG2MAIN_ULP: u8 = 0x31df, unordered;
        /// Front end currents, cascode stage.
        TXFE_ICTRL_STG2CASC_ULP: u8 = 0x31e1, unordered;
        /// Silicon identity bytes.
        CHIP_ID0: u8 = 0x3401, array(4,1), unordered;
        /// Transmit link clock rate for each frame bank.
        SWR_TX_CLK_RATE: u8 = 0x3405, unordered;
        /// Receive clock family.
        TOP_CLK_CFG: u8 = 0x3407, unordered;
        /// Analog clocks.
        CDC_ANA_CLK_CTL: u8 = 0x3408, unordered;
        /// Digital clocks.
        CDC_DIG_CLK_CTL: u8 = 0x3409, unordered;
        /// Converter power modes, one nibble each.
        CDC_TX_ANA_MODE_0_1: u8 = 0x3410, array(2,1), unordered;
        /// Compander enables of the pulse density path.
        CDC_COMP_CTL_0: u8 = 0x3414, unordered;
        /// Converter bias clock.
        CDC_ANA_TX_CLK_CTL: u8 = 0x3417, unordered;
        /// Headphone converter enables.
        CDC_HPH_GAIN_CTL: u8 = 0x344e, unordered;
        /// Earpiece converter enable.
        CDC_EAR_GAIN_CTL: u8 = 0x344f, unordered;
        /// Earpiece source selection.
        CDC_EAR_PATH_CTL: u8 = 0x3450, unordered;
        /// Analog input requests.
        CDC_REQ_CTL: u8 = 0x3457, unordered;
        /// Shared pin selection between microphone kinds.
        CDC_AMIC_CTL: u8 = 0x345a, unordered;
        /// Digital microphone clock scaling.
        CDC_DMIC_CTL: u8 = 0x345b, unordered;
        /// Digital microphone pair clocks.
        CDC_DMIC1_CTL: u8 = 0x345c, array(4,1), unordered;
        /// Digital microphone pair rates, one nibble each.
        CDC_DMIC_RATE_1_2: u8 = 0x3462, array(2,1), unordered;
        /// Receive watchdog controls.
        PDM_WD_CTL0: u8 = 0x3465, array(3,1), unordered;
        /// Interrupt masks.
        INTR_MASK_0: u8 = 0x346b, array(3,1), unordered;
        /// Interrupt status.
        INTR_STATUS_0: u8 = 0x346e, array(3,1), unordered;
        /// Interrupt clear.
        INTR_CLEAR_0: u8 = 0x3471, array(3,1), unordered;
        /// Interrupt polarity.
        INTR_LEVEL_0: u8 = 0x3474, array(3,1), unordered;
        /// Headphone converter rate.
        TOP_CFG0: u8 = 0x3501, unordered;
        /// Interpolator enables, left then right.
        HPHL_RX_PATH_CFG0: u8 = 0x351c, array(2,2), unordered;
        /// Droop correction, left then right.
        HPHL_RX_PATH_CFG1: u8 = 0x351d, array(2,2), unordered;
        /// Crosstalk cancellation enables.
        RX_PATH_CFG2: u8 = 0x3520, unordered;
        /// Crosstalk scale, left then right.
        HPHL_RX_PATH_SEC0: u8 = 0x3521, array(2,4), unordered;
        /// Crosstalk coefficient.
        HPHL_RX_PATH_SEC1: u8 = 0x3522, array(2,4), unordered;
        /// Crosstalk filter delay.
        HPHL_RX_PATH_SEC2: u8 = 0x3523, array(2,4), unordered;
        /// Crosstalk filter gain.
        HPHL_RX_PATH_SEC3: u8 = 0x3524, array(2,4), unordered;
        /// Compander clock and reset, left then right.
        COMP_CTL0: u8 = 0x3540, array(2,0x20), unordered;
        /// Compander shutdown policy.
        COMP_CTL7: u8 = 0x3547, array(2,0x20), unordered;
        /// Compander zone three to six levels.
        COMP_CTL12: u8 = 0x354c, array(2,0x20), unordered;
        /// Compander path gain.
        COMP_CTL17: u8 = 0x3551, array(2,0x20), unordered;
        /// Idle stereo and automatic shutdown.
        CFG0: u8 = 0x3581, unordered;
    }
}
/// First address after the modelled register window.
pub const END: usize = 0x3600;
