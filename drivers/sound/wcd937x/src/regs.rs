//! linux: techpack/audio/asoc/codecs/wcd937x/wcd937x-registers.h.
//! Byte registers carried on the transmit SoundWire control link.
hw::regs! {
    /// Codec analog, digital and headset control registers.
    pub map WCD937X {
        /// Analog bias and bandgap startup.
        ANA_BIAS: u8 = 0x3001, unordered;
        /// Receiver, buck and flyback power.
        ANA_RX_SUPPLIES: u8 = 0x3008, unordered;
        /// Headphone amplifiers and mode.
        ANA_HPH: u8 = 0x3009, unordered;
        /// Earpiece enable.
        ANA_EAR: u8 = 0x300a, unordered;
        /// Earpiece gain and compander bypass.
        ANA_EAR_COMPANDER_CTL: u8 = 0x300b, unordered;
        /// Analog input one.
        ANA_TX_CH1: u8 = 0x300e, unordered;
        /// Analog input two.
        ANA_TX_CH2: u8 = 0x300f, unordered;
        /// Analog input three.
        ANA_TX_CH3: u8 = 0x3010, unordered;
        /// Analog input three high-pass filter.
        ANA_TX_CH3_HPF: u8 = 0x3011, unordered;
        /// Jack switch configuration.
        ANA_MBHC_MECH: u8 = 0x3014, unordered;
        /// Electrical insertion and button sensing.
        ANA_MBHC_ELECT: u8 = 0x3015, unordered;
        /// Impedance ramp control.
        ANA_MBHC_ZDET: u8 = 0x3016, unordered;
        /// Impedance result low.
        ANA_MBHC_RESULT_1: u8 = 0x3017, unordered;
        /// Impedance result high.
        ANA_MBHC_RESULT_2: u8 = 0x3018, unordered;
        /// Button and comparator levels.
        ANA_MBHC_RESULT_3: u8 = 0x3019, unordered;
        /// Button thresholds.
        ANA_MBHC_BTN0: u8 = 0x301a, array(8,1), unordered;
        /// First microphone bias.
        ANA_MICB1: u8 = 0x3022, unordered;
        /// Second microphone bias.
        ANA_MICB2: u8 = 0x3023, unordered;
        /// Bias ramp control.
        ANA_MICB2_RAMP: u8 = 0x3024, unordered;
        /// Third microphone bias.
        ANA_MICB3: u8 = 0x3025, unordered;
        /// Bandgap trim.
        BIAS_VBG_FINE_ADJ: u8 = 0x3029, unordered;
        /// Headset controller clock.
        MBHC_CTL_CLK: u8 = 0x3056, unordered;
        /// Button current source.
        MBHC_CTL_BCS: u8 = 0x305a, unordered;
        /// Microphone bias setup.
        MICB1_TEST_CTL_1: u8 = 0x306b, array(3,3), unordered;
        /// Microphone bias test switches.
        MICB1_TEST_CTL_2: u8 = 0x306c, array(3,3), unordered;
        /// Receiver and transmitter regulator.
        LDORXTX_CONFIG: u8 = 0x312a, unordered;
        /// Class H mode tuning.
        CLASSH_MODE_2: u8 = 0x3098, unordered;
        /// Class H current control.
        CLASSH_MODE_3: u8 = 0x3099, unordered;
        /// Flyback enable.
        FLYBACK_EN: u8 = 0x30a4, unordered;
        /// Negative supply ramp.
        FLYBACK_VNEG_CTRL_1: u8 = 0x30a5, unordered;
        /// Negative supply trim.
        FLYBACK_VNEG_CTRL_4: u8 = 0x30a8, unordered;
        /// Negative supply current trim.
        FLYBACK_VNEGDAC_CTRL_2: u8 = 0x30af, unordered;
        /// Headphone bias.
        RX_BIAS_HPH_LOWPOWER: u8 = 0x30bf, unordered;
        /// Flyback buffer currents.
        RX_BIAS_FLYB_BUFF: u8 = 0x30c7, unordered;
        /// Left headphone volume and compander.
        HPH_L_EN: u8 = 0x30d3, unordered;
        /// Right headphone volume and compander.
        HPH_R_EN: u8 = 0x30d6, unordered;
        /// Headphone receive clock.
        HPH_RDAC_CLK_CTL1: u8 = 0x30d9, unordered;
        /// Headphone quiescent current.
        HPH_PA_CTL1: u8 = 0x30d1, unordered;
        /// Headphone output grounding.
        HPH_PA_CTL2: u8 = 0x30d2, unordered;
        /// Right output test switch.
        HPH_R_ATEST: u8 = 0x30d8, unordered;
        /// Left overcurrent enable.
        HPH_L_TEST: u8 = 0x30d4, unordered;
        /// Right overcurrent enable.
        HPH_R_TEST: u8 = 0x30d7, unordered;
        /// Headphone overcurrent protection.
        HPH_OCP_CTL: u8 = 0x30ce, unordered;
        /// Headphone click suppression timing.
        HPH_CNP_WG_TIME: u8 = 0x30cd, unordered;
        /// Earpiece discharge control.
        EAR_EAR_EN_REG: u8 = 0x30e9, unordered;
        /// Auxiliary amplifier.
        AUX_AUXPA: u8 = 0x3128, unordered;
        /// Sleep clock and trim.
        SLEEP_CTL: u8 = 0x3103, unordered;
        /// Headset detection state control.
        MBHC_NEW_CTL_1: u8 = 0x3120, unordered;
        /// Headset detection multiplexer and voltage reference.
        MBHC_NEW_CTL_2: u8 = 0x3121, unordered;
        /// Insertion debounce and clamp.
        MBHC_NEW_PLUG_DETECT_CTL: u8 = 0x3122, unordered;
        /// Impedance analog control.
        MBHC_NEW_ZDET_ANA_CTL: u8 = 0x3123, unordered;
        /// Impedance ramp shift.
        MBHC_NEW_ZDET_RAMP_CTL: u8 = 0x3124, unordered;
        /// Headset ADC and moisture status.
        MBHC_NEW_FSM_STATUS: u8 = 0x3125, unordered;
        /// Headset ADC reading.
        MBHC_NEW_ADC_RESULT: u8 = 0x3126, unordered;
        /// Analog input multiplexer.
        TX_NEW_TX_CH2_SEL: u8 = 0x3127, unordered;
        /// Headphone amplifier timing.
        HPH_NEW_INT_HPH_TIMER1: u8 = 0x313a, unordered;
        /// Headphone current override.
        HPH_NEW_INT_PA_MISC2: u8 = 0x3138, unordered;
        /// Headphone gain trim.
        HPH_NEW_INT_RDAC_GAIN_CTL: u8 = 0x3132, unordered;
        /// Left distortion trim.
        HPH_NEW_INT_RDAC_HD2_CTL_L: u8 = 0x3133, unordered;
        /// Right distortion trim.
        HPH_NEW_INT_RDAC_HD2_CTL_R: u8 = 0x3136, unordered;
        /// Headphone surge protection.
        HPH_SURGE_HPHLR_SURGE_EN: u8 = 0x30e2, unordered;
        /// Moisture polling.
        MBHC_NEW_INT_MOISTURE_DET_POLLING_CTRL: u8 = 0x31b0, unordered;
        /// Jack detect pull-up.
        MBHC_NEW_INT_MECH_DET_CURRENT: u8 = 0x31b1, unordered;
        /// Silicon identity bytes.
        DIGITAL_CHIP_ID0: u8 = 0x3401, array(4,1), unordered;
        /// Analog clocks.
        DIGITAL_CDC_ANA_CLK_CTL: u8 = 0x3408, unordered;
        /// Digital clocks.
        DIGITAL_CDC_DIG_CLK_CTL: u8 = 0x3409, unordered;
        /// Receiver path controls.
        DIGITAL_CDC_RX0_CTL: u8 = 0x340d, array(3,1), unordered;
        /// Compander controls.
        DIGITAL_CDC_COMP_CTL_0: u8 = 0x3414, unordered;
        /// Headphone gain control.
        DIGITAL_CDC_HPH_GAIN_CTL: u8 = 0x344e, unordered;
        /// Auxiliary gain control.
        DIGITAL_CDC_AUX_GAIN_CTL: u8 = 0x344f, unordered;
        /// Earpiece source selection.
        DIGITAL_CDC_EAR_PATH_CTL: u8 = 0x3450, unordered;
        /// Analog input requests.
        DIGITAL_CDC_REQ_CTL: u8 = 0x3457, unordered;
        /// Digital microphone pair clocks.
        DIGITAL_CDC_DMIC1_CTL: u8 = 0x345c, array(3,1), unordered;
        /// Receive watchdog controls.
        DIGITAL_PDM_WD_CTL0: u8 = 0x3465, array(3,1), unordered;
        /// Interrupt masks.
        DIGITAL_INTR_MASK_0: u8 = 0x346b, array(3,1), unordered;
        /// Interrupt status.
        DIGITAL_INTR_STATUS_0: u8 = 0x346e, array(3,1), unordered;
        /// Interrupt clear.
        DIGITAL_INTR_CLEAR_0: u8 = 0x3471, array(3,1), unordered;
        /// Interrupt polarity.
        DIGITAL_INTR_LEVEL_0: u8 = 0x3474, array(3,1), unordered;
        /// Variant, process and trim fuses.
        DIGITAL_EFUSE_REG_0: u8 = 0x34b0, array(32,1), unordered;
    }
}
