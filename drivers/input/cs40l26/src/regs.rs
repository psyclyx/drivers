//! Register offsets from cs40l26.h.
hw::regs! {
    /// CS40L26 32-bit register file. The serial control port publishes no DMA writes.
    pub map CS40L26 {
        /// Device identity.
        DEVID: u32 = 0x0000_0000, unordered;
        /// Metal revision.
        REVID: u32 = 0x0000_0004, unordered;
        /// Test register access key.
        TEST_KEY_CTRL: u32 = 0x0000_0040, unordered;
        /// Global power.
        GLOBAL_ENABLES: u32 = 0x0000_2014, unordered;
        /// Brownout protection.
        BLOCK_ENABLES2: u32 = 0x0000_201c, unordered;
        /// Fault release strobes.
        ERROR_RELEASE: u32 = 0x0000_2034, unordered;
        /// Memory readiness.
        PWRMGT_CTL: u32 = 0x0000_2900, unordered;
        /// Latched wake source.
        PWRMGT_STS: u32 = 0x0000_290c, unordered;
        /// GPIO pad configuration.
        GPIO_PAD_CONTROL: u32 = 0x0000_242c, unordered;
        /// Reference clock and PLL loop.
        REFCLK_INPUT: u32 = 0x0000_2c04, unordered;
        /// DSP sample rate.
        GLOBAL_SAMPLE_RATE:u32=0x0000_2c0c, unordered;
        /// Reference clock detector.
        PLL_REFCLK_DETECT_0: u32 = 0x0000_2c28, unordered;
        /// Boost voltage.
        VBST_CTL_1: u32 = 0x0000_3800, unordered;
        /// Boost clamp.
        VBST_CTL_2: u32 = 0x0000_3804, unordered;
        /// Converter peak current.
        BST_IPK_CTL: u32 = 0x0000_3808, unordered;
        /// Discontinuous conduction.
        BST_DCM_CTL: u32 = 0x0000_381c, unordered;
        /// Voltage and current monitor filter.
        MONITOR_FILT: u32 = 0x0000_4008, unordered;
        /// Voltage monitor decimator and overflow.
        SPKMON_VMON_DEC_OUT_DATA: u32 = 0x0000_41b4, unordered;
        /// ASP lanes.
        ASP_ENABLES1: u32 = 0x0000_4800, unordered;
        /// ASP format.
        ASP_CONTROL2: u32 = 0x0000_4808, unordered;
        /// Receive slots.
        ASP_FRAME_CONTROL5: u32 = 0x0000_4820, unordered;
        /// Receive word length.
        ASP_DATA_CONTROL5: u32 = 0x0000_4840, unordered;
        /// DAC source.
        DACPCM1_INPUT: u32 = 0x0000_4c00, unordered;
        /// ASP feedback source.
        ASPTX1_INPUT: u32 = 0x0000_4c20, unordered;
        /// DSP first input.
        DSP1RX1_INPUT: u32 = 0x0000_4c40, unordered;
        /// DSP fifth input.
        DSP1RX5_INPUT: u32 = 0x0000_4c50, unordered;
        /// Auxiliary gate source.
        NGATE1_INPUT: u32 = 0x0000_4c60, unordered;
        /// VP brownout.
        VPBR_CONFIG: u32 = 0x0000_6404, unordered;
        /// VBST brownout.
        VBBR_CONFIG: u32 = 0x0000_6408, unordered;
        /// VP attenuation.
        VPBR_STATUS: u32 = 0x0000_640c, unordered;
        /// VBST attenuation.
        VBBR_STATUS: u32 = 0x0000_6410, unordered;
        /// Main noise gate.
        NG_CONFIG: u32 = 0x0000_6808, unordered;
        /// Auxiliary gate.
        MIXER_NGATE_CH1_CFG: u32 = 0x0001_2004, unordered;
        /// DC watchdog.
        ALIVE_DCIN_WD: u32 = 0x0000_7424, unordered;
        /// Output clip level.
        DIGPWM_CONFIG2: u32 = 0x0000_7068, unordered;
        /// Output impedance.
        TST_DAC_MSM_CONFIG: u32 = 0x0000_7404, unordered;
        /// Boost test control.
        TEST_LBST: u32 = 0x0000_391c, unordered;
        /// Combined interrupt.
        IRQ1_STATUS: u32 = 0x0001_0004, unordered;
        /// Interrupt status W1C.
        IRQ1_EINT_1: u32 = 0x0001_0010, unordered;
        /// Brownout status W1C.
        IRQ1_EINT_2: u32 = 0x0001_0014, unordered;
        /// Interrupt masks.
        IRQ1_MASK_1: u32 = 0x0001_0110, unordered;
        /// Brownout masks.
        IRQ1_MASK_2: u32 = 0x0001_0114, unordered;
        /// Message to firmware.
        DSP_VIRTUAL1_MBOX_1: u32 = 0x0001_3020, unordered;
        /// X RAM.
        DSP1_XMEM_UNPACKED24_0: u32 = 0x0280_0000, unordered;
        /// HALO control.
        DSP1_CCM_CORE_CONTROL: u32 = 0x02bc_1000, unordered;
    }
}
