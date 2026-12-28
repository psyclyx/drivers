//! Registers of the D-PHY v7.2 and its 3 nm PLL.
//! linux: dsi_phy_hw_v7_2.c and dsi_pll_3nm.h.
hw::regs! {
    /// V7.2 D-PHY.
    pub map PHY {
        /// Bit and pixel clock divisions.
        CLK_CFG0: u32 = 0x010, unordered;
        /// PLL source, global clock and its selection before a resync.
        CLK_CFG1: u32 = 0x014, unordered;
        /// Global settings.
        GLBL_CTRL: u32 = 0x018, unordered;
        /// Resynchronization FIFO.
        RBUF_CTRL: u32 = 0x01c, unordered;
        /// First regulator setting.
        VREG_CTRL_0: u32 = 0x020, unordered;
        /// Power.
        CTRL_0: u32 = 0x024, unordered;
        /// PLL reset.
        CTRL_1: u32 = 0x028, unordered;
        /// Rate mode.
        CTRL_2: u32 = 0x02c, unordered;
        /// Clock output to the display clock controller.
        CTRL_3: u32 = 0x030, unordered;
        /// Logical lanes 0 and 1.
        LANE_CFG0: u32 = 0x034, unordered;
        /// Logical lanes 2 and 3.
        LANE_CFG1: u32 = 0x038, unordered;
        /// PLL power.
        PLL_CNTRL: u32 = 0x03c, unordered;
        /// Lane power.
        LANE_CTRL0: u32 = 0x0a0, unordered;
        /// Request ULPS.
        LANE_CTRL1: u32 = 0x0a4, unordered;
        /// Exit ULPS.
        LANE_CTRL2: u32 = 0x0a8, unordered;
        /// Force stop.
        LANE_CTRL3: u32 = 0x0ac, unordered;
        /// D-PHY timing bytes.
        TIMING_CTRL: u32 = 0x0b4, array(14, 4), unordered;
        /// High-speed drive.
        GLBL_HSTX_STR_CTRL_0: u32 = 0x0ec, unordered;
        /// Top resistor code offset.
        GLBL_RESCODE_OFFSET_TOP_CTRL: u32 = 0x0f4, unordered;
        /// Bottom resistor code offset.
        GLBL_RESCODE_OFFSET_BOT_CTRL: u32 = 0x0f8, unordered;
        /// Low-power drive.
        GLBL_LPTX_STR_CTRL: u32 = 0x100, unordered;
        /// Pre-emphasis.
        GLBL_PEMPH_CTRL_0: u32 = 0x104, unordered;
        /// Drive from calibration or from software.
        GLBL_STR_SWI_CAL_SEL_CTRL: u32 = 0x10c, unordered;
        /// Second regulator setting.
        VREG_CTRL_1: u32 = 0x110, unordered;
        /// Pad clamps.
        CTRL_4: u32 = 0x114, unordered;
        /// Reset of the analog domain.
        GLBL_DIGTOP_SPARE4: u32 = 0x128, unordered;
        /// Reference generator ready.
        PHY_STATUS: u32 = 0x140, unordered;
        /// Lanes outside ULPS.
        LANE_STATUS0: u32 = 0x148, unordered;
        /// Lane stop state.
        LANE_STATUS1: u32 = 0x14c, unordered;
        /// Vote for the reference generator.
        GLBL_DIGTOP_SPARE10: u32 = 0x1ac, unordered;
        /// First lane setting.
        LN_CFG0: u32 = 0x200, array(5, 0x80), unordered;
        /// Second lane setting.
        LN_CFG1: u32 = 0x204, array(5, 0x80), unordered;
        /// Third lane setting.
        LN_CFG2: u32 = 0x208, array(5, 0x80), unordered;
        /// Pin polarity.
        LN_PIN_SWAP: u32 = 0x210, array(5, 0x80), unordered;
        /// Low-power receive.
        LN_LPRX_CTRL: u32 = 0x214, array(5, 0x80), unordered;
        /// Transmit control.
        LN_TX_DCTRL: u32 = 0x218, array(5, 0x80), unordered;
    }
}
hw::regs! {
    /// 3 nm DSI PLL.
    pub map PLL {
        /// Analog controls one.
        PLL_ANALOG_CONTROLS_ONE: u32 = 0x000, unordered;
        /// Analog controls two.
        PLL_ANALOG_CONTROLS_TWO: u32 = 0x004, unordered;
        /// Int loop settings.
        PLL_INT_LOOP_SETTINGS: u32 = 0x008, unordered;
        /// Int loop settings two.
        PLL_INT_LOOP_SETTINGS_TWO: u32 = 0x00c, unordered;
        /// Analog controls three.
        PLL_ANALOG_CONTROLS_THREE: u32 = 0x010, unordered;
        /// Analog controls four.
        PLL_ANALOG_CONTROLS_FOUR: u32 = 0x014, unordered;
        /// Analog controls five.
        PLL_ANALOG_CONTROLS_FIVE: u32 = 0x018, unordered;
        /// Int loop controls.
        PLL_INT_LOOP_CONTROLS: u32 = 0x01c, unordered;
        /// Dsm divider.
        PLL_DSM_DIVIDER: u32 = 0x020, unordered;
        /// Feedback divider.
        PLL_FEEDBACK_DIVIDER: u32 = 0x024, unordered;
        /// System muxes.
        PLL_SYSTEM_MUXES: u32 = 0x028, unordered;
        /// Freq update control overrides.
        PLL_FREQ_UPDATE_CONTROL_OVERRIDES: u32 = 0x02c, unordered;
        /// Cmode.
        PLL_CMODE: u32 = 0x030, unordered;
        /// Psm ctrl.
        PLL_PSM_CTRL: u32 = 0x034, unordered;
        /// Rsm ctrl.
        PLL_RSM_CTRL: u32 = 0x038, unordered;
        /// Vco tune map.
        PLL_VCO_TUNE_MAP: u32 = 0x03c, unordered;
        /// Cntrl.
        PLL_PLL_CNTRL: u32 = 0x040, unordered;
        /// Calibration settings.
        PLL_CALIBRATION_SETTINGS: u32 = 0x044, unordered;
        /// Band sel cal timer low.
        PLL_BAND_SEL_CAL_TIMER_LOW: u32 = 0x048, unordered;
        /// Band sel cal timer high.
        PLL_BAND_SEL_CAL_TIMER_HIGH: u32 = 0x04c, unordered;
        /// Band sel cal settings.
        PLL_BAND_SEL_CAL_SETTINGS: u32 = 0x050, unordered;
        /// Band sel min.
        PLL_BAND_SEL_MIN: u32 = 0x054, unordered;
        /// Band sel max.
        PLL_BAND_SEL_MAX: u32 = 0x058, unordered;
        /// Band sel pfilt.
        PLL_BAND_SEL_PFILT: u32 = 0x05c, unordered;
        /// Band sel ifilt.
        PLL_BAND_SEL_IFILT: u32 = 0x060, unordered;
        /// Band sel cal settings two.
        PLL_BAND_SEL_CAL_SETTINGS_TWO: u32 = 0x064, unordered;
        /// Band sel cal settings three.
        PLL_BAND_SEL_CAL_SETTINGS_THREE: u32 = 0x068, unordered;
        /// Band sel cal settings four.
        PLL_BAND_SEL_CAL_SETTINGS_FOUR: u32 = 0x06c, unordered;
        /// Band sel icode high.
        PLL_BAND_SEL_ICODE_HIGH: u32 = 0x070, unordered;
        /// Band sel icode low.
        PLL_BAND_SEL_ICODE_LOW: u32 = 0x074, unordered;
        /// Freq detect settings one.
        PLL_FREQ_DETECT_SETTINGS_ONE: u32 = 0x078, unordered;
        /// Freq detect thresh.
        PLL_FREQ_DETECT_THRESH: u32 = 0x07c, unordered;
        /// Freq det refclk high.
        PLL_FREQ_DET_REFCLK_HIGH: u32 = 0x080, unordered;
        /// Freq det refclk low.
        PLL_FREQ_DET_REFCLK_LOW: u32 = 0x084, unordered;
        /// Freq det pllclk high.
        PLL_FREQ_DET_PLLCLK_HIGH: u32 = 0x088, unordered;
        /// Freq det pllclk low.
        PLL_FREQ_DET_PLLCLK_LOW: u32 = 0x08c, unordered;
        /// Pfilt.
        PLL_PFILT: u32 = 0x090, unordered;
        /// Ifilt.
        PLL_IFILT: u32 = 0x094, unordered;
        /// Gain.
        PLL_PLL_GAIN: u32 = 0x098, unordered;
        /// Icode low.
        PLL_ICODE_LOW: u32 = 0x09c, unordered;
        /// Icode high.
        PLL_ICODE_HIGH: u32 = 0x0a0, unordered;
        /// Lockdet.
        PLL_LOCKDET: u32 = 0x0a4, unordered;
        /// Outdiv.
        PLL_OUTDIV: u32 = 0x0a8, unordered;
        /// Fastlock control.
        PLL_FASTLOCK_CONTROL: u32 = 0x0ac, unordered;
        /// Pass out override one.
        PLL_PASS_OUT_OVERRIDE_ONE: u32 = 0x0b0, unordered;
        /// Pass out override two.
        PLL_PASS_OUT_OVERRIDE_TWO: u32 = 0x0b4, unordered;
        /// Core override.
        PLL_CORE_OVERRIDE: u32 = 0x0b8, unordered;
        /// Core input override.
        PLL_CORE_INPUT_OVERRIDE: u32 = 0x0bc, unordered;
        /// Rate change.
        PLL_RATE_CHANGE: u32 = 0x0c0, unordered;
        /// Digital timers.
        PLL_PLL_DIGITAL_TIMERS: u32 = 0x0c4, unordered;
        /// Digital timers two.
        PLL_PLL_DIGITAL_TIMERS_TWO: u32 = 0x0c8, unordered;
        /// Decimal div start.
        PLL_DECIMAL_DIV_START: u32 = 0x0cc, unordered;
        /// Frac div start low.
        PLL_FRAC_DIV_START_LOW: u32 = 0x0d0, unordered;
        /// Frac div start mid.
        PLL_FRAC_DIV_START_MID: u32 = 0x0d4, unordered;
        /// Frac div start high.
        PLL_FRAC_DIV_START_HIGH: u32 = 0x0d8, unordered;
        /// Dec frac muxes.
        PLL_DEC_FRAC_MUXES: u32 = 0x0dc, unordered;
        /// Decimal div start 1.
        PLL_DECIMAL_DIV_START_1: u32 = 0x0e0, unordered;
        /// Frac div start low 1.
        PLL_FRAC_DIV_START_LOW_1: u32 = 0x0e4, unordered;
        /// Frac div start mid 1.
        PLL_FRAC_DIV_START_MID_1: u32 = 0x0e8, unordered;
        /// Frac div start high 1.
        PLL_FRAC_DIV_START_HIGH_1: u32 = 0x0ec, unordered;
        /// Decimal div start 2.
        PLL_DECIMAL_DIV_START_2: u32 = 0x0f0, unordered;
        /// Frac div start low 2.
        PLL_FRAC_DIV_START_LOW_2: u32 = 0x0f4, unordered;
        /// Frac div start mid 2.
        PLL_FRAC_DIV_START_MID_2: u32 = 0x0f8, unordered;
        /// Frac div start high 2.
        PLL_FRAC_DIV_START_HIGH_2: u32 = 0x0fc, unordered;
        /// Mash control.
        PLL_MASH_CONTROL: u32 = 0x100, unordered;
        /// Ssc stepsize low.
        PLL_SSC_STEPSIZE_LOW: u32 = 0x104, unordered;
        /// Ssc stepsize high.
        PLL_SSC_STEPSIZE_HIGH: u32 = 0x108, unordered;
        /// Ssc div per low.
        PLL_SSC_DIV_PER_LOW: u32 = 0x10c, unordered;
        /// Ssc div per high.
        PLL_SSC_DIV_PER_HIGH: u32 = 0x110, unordered;
        /// Ssc adjper low.
        PLL_SSC_ADJPER_LOW: u32 = 0x114, unordered;
        /// Ssc adjper high.
        PLL_SSC_ADJPER_HIGH: u32 = 0x118, unordered;
        /// Ssc mux control.
        PLL_SSC_MUX_CONTROL: u32 = 0x11c, unordered;
        /// Ssc stepsize low 1.
        PLL_SSC_STEPSIZE_LOW_1: u32 = 0x120, unordered;
        /// Ssc stepsize high 1.
        PLL_SSC_STEPSIZE_HIGH_1: u32 = 0x124, unordered;
        /// Ssc div per low 1.
        PLL_SSC_DIV_PER_LOW_1: u32 = 0x128, unordered;
        /// Ssc div per high 1.
        PLL_SSC_DIV_PER_HIGH_1: u32 = 0x12c, unordered;
        /// Ssc adjper low 1.
        PLL_SSC_ADJPER_LOW_1: u32 = 0x130, unordered;
        /// Ssc adjper high 1.
        PLL_SSC_ADJPER_HIGH_1: u32 = 0x134, unordered;
        /// Ssc stepsize low 2.
        PLL_SSC_STEPSIZE_LOW_2: u32 = 0x138, unordered;
        /// Ssc stepsize high 2.
        PLL_SSC_STEPSIZE_HIGH_2: u32 = 0x13c, unordered;
        /// Ssc div per low 2.
        PLL_SSC_DIV_PER_LOW_2: u32 = 0x140, unordered;
        /// Ssc div per high 2.
        PLL_SSC_DIV_PER_HIGH_2: u32 = 0x144, unordered;
        /// Ssc adjper low 2.
        PLL_SSC_ADJPER_LOW_2: u32 = 0x148, unordered;
        /// Ssc adjper high 2.
        PLL_SSC_ADJPER_HIGH_2: u32 = 0x14c, unordered;
        /// Ssc control.
        PLL_SSC_CONTROL: u32 = 0x150, unordered;
        /// Outdiv rate.
        PLL_PLL_OUTDIV_RATE: u32 = 0x154, unordered;
        /// Lockdet rate 1.
        PLL_PLL_LOCKDET_RATE_1: u32 = 0x158, unordered;
        /// Lockdet rate 2.
        PLL_PLL_LOCKDET_RATE_2: u32 = 0x15c, unordered;
        /// Prop gain rate 1.
        PLL_PLL_PROP_GAIN_RATE_1: u32 = 0x160, unordered;
        /// Prop gain rate 2.
        PLL_PLL_PROP_GAIN_RATE_2: u32 = 0x164, unordered;
        /// Band sel rate 1.
        PLL_PLL_BAND_SEL_RATE_1: u32 = 0x168, unordered;
        /// Band sel rate 2.
        PLL_PLL_BAND_SEL_RATE_2: u32 = 0x16c, unordered;
        /// Int gain ifilt band 1.
        PLL_PLL_INT_GAIN_IFILT_BAND_1: u32 = 0x170, unordered;
        /// Int gain ifilt band 2.
        PLL_PLL_INT_GAIN_IFILT_BAND_2: u32 = 0x174, unordered;
        /// Fl int gain pfilt band 1.
        PLL_PLL_FL_INT_GAIN_PFILT_BAND_1: u32 = 0x178, unordered;
        /// Fl int gain pfilt band 2.
        PLL_PLL_FL_INT_GAIN_PFILT_BAND_2: u32 = 0x17c, unordered;
        /// Fastlock en band.
        PLL_PLL_FASTLOCK_EN_BAND: u32 = 0x180, unordered;
        /// Freq tune accum init mid.
        PLL_FREQ_TUNE_ACCUM_INIT_MID: u32 = 0x184, unordered;
        /// Freq tune accum init high.
        PLL_FREQ_TUNE_ACCUM_INIT_HIGH: u32 = 0x188, unordered;
        /// Freq tune accum init mux.
        PLL_FREQ_TUNE_ACCUM_INIT_MUX: u32 = 0x18c, unordered;
        /// Lock override.
        PLL_PLL_LOCK_OVERRIDE: u32 = 0x190, unordered;
        /// Lock delay.
        PLL_PLL_LOCK_DELAY: u32 = 0x194, unordered;
        /// Lock min delay.
        PLL_PLL_LOCK_MIN_DELAY: u32 = 0x198, unordered;
        /// Clock inverters.
        PLL_CLOCK_INVERTERS: u32 = 0x19c, unordered;
        /// Spare and jpc overrides.
        PLL_SPARE_AND_JPC_OVERRIDES: u32 = 0x1a0, unordered;
        /// Bias control 1.
        PLL_BIAS_CONTROL_1: u32 = 0x1a4, unordered;
        /// Bias control 2.
        PLL_BIAS_CONTROL_2: u32 = 0x1a8, unordered;
        /// Alog obsv bus ctrl 1.
        PLL_ALOG_OBSV_BUS_CTRL_1: u32 = 0x1ac, unordered;
        /// Common status one.
        PLL_COMMON_STATUS_ONE: u32 = 0x1b0, unordered;
        /// Common status two.
        PLL_COMMON_STATUS_TWO: u32 = 0x1b4, unordered;
        /// Band sel cal.
        PLL_BAND_SEL_CAL: u32 = 0x1b8, unordered;
        /// Icode accum status low.
        PLL_ICODE_ACCUM_STATUS_LOW: u32 = 0x1cc, unordered;
        /// Icode accum status high.
        PLL_ICODE_ACCUM_STATUS_HIGH: u32 = 0x1c0, unordered;
        /// Fd out low.
        PLL_FD_OUT_LOW: u32 = 0x1c4, unordered;
        /// Fd out high.
        PLL_FD_OUT_HIGH: u32 = 0x1c8, unordered;
        /// Alog obsv bus status 1.
        PLL_ALOG_OBSV_BUS_STATUS_1: u32 = 0x1bc, unordered;
        /// Misc config.
        PLL_PLL_MISC_CONFIG: u32 = 0x1d0, unordered;
        /// Fll config.
        PLL_FLL_CONFIG: u32 = 0x1d4, unordered;
        /// Fll freq acq time.
        PLL_FLL_FREQ_ACQ_TIME: u32 = 0x1d8, unordered;
        /// Fll code0.
        PLL_FLL_CODE0: u32 = 0x1dc, unordered;
        /// Fll code1.
        PLL_FLL_CODE1: u32 = 0x1e0, unordered;
        /// Fll gain0.
        PLL_FLL_GAIN0: u32 = 0x1e4, unordered;
        /// Fll gain1.
        PLL_FLL_GAIN1: u32 = 0x1e8, unordered;
        /// Sw reset.
        PLL_SW_RESET: u32 = 0x1ec, unordered;
        /// Fast pwrup.
        PLL_FAST_PWRUP: u32 = 0x1f0, unordered;
        /// Locktime0.
        PLL_LOCKTIME0: u32 = 0x1f4, unordered;
        /// Locktime1.
        PLL_LOCKTIME1: u32 = 0x1f8, unordered;
        /// Debug bus sel.
        PLL_DEBUG_BUS_SEL: u32 = 0x1fc, unordered;
        /// Debug bus0.
        PLL_DEBUG_BUS0: u32 = 0x200, unordered;
        /// Debug bus1.
        PLL_DEBUG_BUS1: u32 = 0x204, unordered;
        /// Debug bus2.
        PLL_DEBUG_BUS2: u32 = 0x208, unordered;
        /// Debug bus3.
        PLL_DEBUG_BUS3: u32 = 0x20c, unordered;
        /// Analog fll control overrides.
        PLL_ANALOG_FLL_CONTROL_OVERRIDES: u32 = 0x210, unordered;
        /// Vco config.
        PLL_VCO_CONFIG: u32 = 0x214, unordered;
        /// Vco cal code1 mode0 status.
        PLL_VCO_CAL_CODE1_MODE0_STATUS: u32 = 0x218, unordered;
        /// Vco cal code1 mode1 status.
        PLL_VCO_CAL_CODE1_MODE1_STATUS: u32 = 0x21c, unordered;
        /// Reset sm status.
        PLL_RESET_SM_STATUS: u32 = 0x220, unordered;
        /// Tdc offset.
        PLL_TDC_OFFSET: u32 = 0x224, unordered;
        /// Ps3 pwrdown controls.
        PLL_PS3_PWRDOWN_CONTROLS: u32 = 0x228, unordered;
        /// Ps4 pwrdown controls.
        PLL_PS4_PWRDOWN_CONTROLS: u32 = 0x22c, unordered;
        /// Rst controls.
        PLL_PLL_RST_CONTROLS: u32 = 0x230, unordered;
        /// Gear band select controls.
        PLL_GEAR_BAND_SELECT_CONTROLS: u32 = 0x234, unordered;
        /// Psm clk controls.
        PLL_PSM_CLK_CONTROLS: u32 = 0x238, unordered;
        /// System muxes 2.
        PLL_SYSTEM_MUXES_2: u32 = 0x23c, unordered;
        /// Vco config 1.
        PLL_VCO_CONFIG_1: u32 = 0x240, unordered;
        /// Vco config 2.
        PLL_VCO_CONFIG_2: u32 = 0x244, unordered;
        /// Clock inverters 1.
        PLL_CLOCK_INVERTERS_1: u32 = 0x248, unordered;
        /// Clock inverters 2.
        PLL_CLOCK_INVERTERS_2: u32 = 0x24c, unordered;
        /// Cmode 1.
        PLL_CMODE_1: u32 = 0x250, unordered;
        /// Cmode 2.
        PLL_CMODE_2: u32 = 0x254, unordered;
        /// Analog controls five 1.
        PLL_ANALOG_CONTROLS_FIVE_1: u32 = 0x258, unordered;
        /// Analog controls five 2.
        PLL_ANALOG_CONTROLS_FIVE_2: u32 = 0x25c, unordered;
        /// Perf optimize.
        PLL_PERF_OPTIMIZE: u32 = 0x260, unordered;
    }
}
