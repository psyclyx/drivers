//! linux: cs35l41.h, cs35l41.c errata and wm_adsp.c HALO registers.
hw::regs! {
    /// CS35L41 32-bit register file. The serial control port publishes no DMA writes.
    pub map CS35L41 {
        /// Device identity.
        DEVID: u32 = 0x0000_0000, unordered;
        /// Silicon revision.
        REVID: u32 = 0x0000_0004, unordered;
        /// Trim layout.
        OTPID: u32 = 0x0000_0010, unordered;
        /// Protected register key.
        TEST_KEY_CTL: u32 = 0x0000_0040, unordered;
        /// First OTP word.
        OTP_MEM0: u32 = 0x0000_0400, unordered;
        /// Global power.
        PWR_CTRL1: u32 = 0x0000_2014, unordered;
        /// Amplifier, monitor ADCs and boost.
        PWR_CTRL2: u32 = 0x0000_2018, unordered;
        /// Class H and synchronization.
        PWR_CTRL3: u32 = 0x0000_201c, unordered;
        /// Speaker mute.
        AMP_OUT_MUTE: u32 = 0x0000_2024, unordered;
        /// Protection release.
        PROTECT_REL_ERR_IGN: u32 = 0x0000_2034, unordered;
        /// Pad routing.
        GPIO_PAD_CONTROL: u32 = 0x0000_242c, unordered;
        /// Hibernate power manager.
        PWRMGT_CTL: u32 = 0x0000_2900, unordered;
        /// Hibernate wake source.
        WAKESRC_CTL: u32 = 0x0000_2904, unordered;
        /// Power manager status.
        PWRMGT_STS: u32 = 0x0000_2908, unordered;
        /// Reference clock.
        PLL_CLK_CTRL: u32 = 0x0000_2c04, unordered;
        /// Global sample rate.
        GLOBAL_CLK_CTRL: u32 = 0x0000_2c0c, unordered;
        /// Frame monitor.
        TST_FS_MON0: u32 = 0x0000_2d10, unordered;
        /// Multi-device sync.
        MDSYNC_EN: u32 = 0x0000_3400, unordered;
        /// Boost voltage.
        BSTCVRT_VCTRL1: u32 = 0x0000_3800, unordered;
        /// Boost source.
        BSTCVRT_VCTRL2: u32 = 0x0000_3804, unordered;
        /// Peak current.
        BSTCVRT_PEAK_CUR: u32 = 0x0000_3808, unordered;
        /// Boost control coefficients.
        BSTCVRT_COEFF: u32 = 0x0000_3810, unordered;
        /// Inductor and slope.
        BSTCVRT_SLOPE_LBST: u32 = 0x0000_3814, unordered;
        /// Converter mode.
        BSTCVRT_DCM_CTRL: u32 = 0x0000_381c, unordered;
        /// IV monitor synchronization.
        VIMON_SPKMON_RESYNC: u32 = 0x0000_4100, unordered;
        /// Temperature warning threshold.
        DTEMP_WARN_THLD: u32 = 0x0000_4220, unordered;
        /// VP and VBST monitor rates.
        VPVBST_FS_SEL: u32 = 0x0000_4400, unordered;
        /// Serial port lane enables.
        SP_ENABLES: u32 = 0x0000_4800, unordered;
        /// Serial bit clock index.
        SP_RATE_CTRL: u32 = 0x0000_4804, unordered;
        /// Serial format.
        SP_FORMAT: u32 = 0x0000_4808, unordered;
        /// SDOUT high impedance.
        SP_HIZ_CTRL: u32 = 0x0000_480c, unordered;
        /// Transmit slots.
        SP_FRAME_TX_SLOT: u32 = 0x0000_4810, unordered;
        /// Receive slots.
        SP_FRAME_RX_SLOT: u32 = 0x0000_4820, unordered;
        /// Transmit word length.
        SP_TX_WL: u32 = 0x0000_4830, unordered;
        /// Receive word length.
        SP_RX_WL: u32 = 0x0000_4840, unordered;
        /// Main amplifier data source.
        DAC_PCM1_SRC: u32 = 0x0000_4c00, unordered;
        /// Transmit lane one source.
        ASP_TX1_SRC: u32 = 0x0000_4c20, unordered;
        /// Transmit lane two source.
        ASP_TX2_SRC: u32 = 0x0000_4c24, unordered;
        /// Transmit lane three source.
        ASP_TX3_SRC: u32 = 0x0000_4c28, unordered;
        /// Transmit lane four source.
        ASP_TX4_SRC: u32 = 0x0000_4c2c, unordered;
        /// First DSP input source.
        DSP1_RX1_SRC: u32 = 0x0000_4c40, unordered;
        /// Second DSP input source.
        DSP1_RX2_SRC: u32 = 0x0000_4c44, unordered;
        /// Third DSP input source.
        DSP1_RX3_SRC: u32 = 0x0000_4c48, unordered;
        /// Fourth DSP input source.
        DSP1_RX4_SRC: u32 = 0x0000_4c4c, unordered;
        /// Fifth DSP input source.
        DSP1_RX5_SRC: u32 = 0x0000_4c50, unordered;
        /// Sixth DSP input source.
        DSP1_RX6_SRC: u32 = 0x0000_4c54, unordered;
        /// Seventh DSP input source.
        DSP1_RX7_SRC: u32 = 0x0000_4c58, unordered;
        /// Eighth DSP input source.
        DSP1_RX8_SRC: u32 = 0x0000_4c5c, unordered;
        /// PCM attenuation and inversion.
        AMP_DIG_VOL_CTRL: u32 = 0x0000_6000, unordered;
        /// Class H tracking.
        CLASSH_CFG: u32 = 0x0000_6800, unordered;
        /// Weak FET settings.
        WKFET_CFG: u32 = 0x0000_6804, unordered;
        /// Noise gate.
        NG_CFG: u32 = 0x0000_6808, unordered;
        /// PCM gain and zero crossing.
        AMP_GAIN_CTRL: u32 = 0x0000_6c04, unordered;
        /// Power and protection status.
        IRQ1_STATUS1: u32 = 0x0001_0010, unordered;
        /// Firmware events.
        IRQ1_STATUS2: u32 = 0x0001_0014, unordered;
        /// PLL and OTP faults.
        IRQ1_STATUS3: u32 = 0x0001_0018, unordered;
        /// OTP boot status.
        IRQ1_STATUS4: u32 = 0x0001_001c, unordered;
        /// Live PLL lock status.
        IRQ1_RAW_STATUS3: u32 = 0x0001_0098, unordered;
        /// Power and protection mask.
        IRQ1_MASK1: u32 = 0x0001_0110, unordered;
        /// Firmware event mask.
        IRQ1_MASK2: u32 = 0x0001_0114, unordered;
        /// PLL mask.
        IRQ1_MASK3: u32 = 0x0001_0118, unordered;
        /// OTP mask.
        IRQ1_MASK4: u32 = 0x0001_011c, unordered;
        /// Group one debounce.
        IRQ1_DB3: u32 = 0x0001_0318, unordered;
        /// Driver mailbox status.
        IRQ2_STATUS2: u32 = 0x0001_0814, unordered;
        /// Group two debounce.
        IRQ2_DB3: u32 = 0x0001_0b18, unordered;
        /// First GPIO control.
        GPIO1_CTRL1: u32 = 0x0001_1008, unordered;
        /// Second GPIO control.
        GPIO2_CTRL1: u32 = 0x0001_100c, unordered;
        /// DSP noise gate one.
        MIXER_NGATE_CH1_CFG: u32 = 0x0001_2004, unordered;
        /// DSP noise gate two.
        MIXER_NGATE_CH2_CFG: u32 = 0x0001_2008, unordered;
        /// CSPL state.
        DSP_MBOX_2: u32 = 0x0001_3004, unordered;
        /// CSPL command.
        DSP_VIRT1_MBOX_1: u32 = 0x0001_3020, unordered;
        /// Firmware global enable policy.
        DSP_VIRT1_MBOX_8: u32 = 0x0001_303c, unordered;
        /// Firmware event payload.
        DSP_VIRT2_MBOX_3: u32 = 0x0001_3048, unordered;
        /// DSP reset.
        DSP1_CORE_SOFT_RESET: u32 = 0x02b8_0010, unordered;
        /// First input rate.
        DSP1_RX1_RATE: u32 = 0x02b8_0080, unordered;
        /// First output rate.
        DSP1_TX1_RATE: u32 = 0x02b8_0280, unordered;
        /// DSP reset and run.
        DSP1_CCM_CORE_CTRL: u32 = 0x02bc_1000, unordered;
        /// X memory access priority.
        DSP1_XM_ACCEL_PL0_PRI: u32 = 0x02bc_2020, unordered;
        /// Y memory access priority.
        DSP1_YM_ACCEL_PL0_PRI: u32 = 0x02bc_20e0, unordered;
        /// First MPU region.
        DSP1_MPU_XM_ACCESS0: u32 = 0x02bc_3000, unordered;
        /// MPU key.
        DSP1_MPU_LOCK_CONFIG: u32 = 0x02bc_3140, unordered;
        /// DSP watchdog.
        DSP1_WDT_CONTROL: u32 = 0x02bc_7000, unordered;
        /// Factory trim override.
        OTP_TRIM_30: u32 = 0x0000_7418, unordered;
        /// A0 protected setting.
        TEST_54: u32 = 0x0000_0054, unordered;
        /// Output stage power transition.
        TEST_2084: u32 = 0x0000_2084, unordered;
        /// A0 PLL setting.
        TEST_3014: u32 = 0x0000_3014, unordered;
        /// A0 boost setting.
        TEST_3854: u32 = 0x0000_3854, unordered;
        /// Monitor erratum.
        TEST_4310: u32 = 0x0000_4310, unordered;
    }
}
