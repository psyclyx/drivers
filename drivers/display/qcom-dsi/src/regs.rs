//! linux: dsi_ctrl_reg.h, dsi_phy_hw_v3_0.c and dsi_ctrl_hw_2_2.c.
hw::regs! {
    /// Separate shared DISP_CC_MISC window.
    pub map DISP_CC {
        /// Per-link clock gating and PHY reset disable.
        MISC: u32 = 0x0, unordered;
    }
}
hw::regs! {
    /// 6G DSI host.
    pub map DSI {
        /// Raw controller revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Host and engine enables.
        CTRL: u32 = 0x004, unordered;
        /// Engine status.
        STATUS: u32 = 0x008, unordered;
        /// Lane and command FIFO status.
        FIFO_STATUS: u32 = 0x00c, unordered;
        /// Blanking, format and channel.
        VIDEO_MODE_CTRL: u32 = 0x010, unordered;
        /// RGB swap.
        VIDEO_MODE_DATA_CTRL: u32 = 0x020, unordered;
        /// Horizontal active edges.
        VIDEO_MODE_ACTIVE_H: u32 = 0x024, unordered;
        /// Vertical active edges.
        VIDEO_MODE_ACTIVE_V: u32 = 0x028, unordered;
        /// Frame totals minus one.
        VIDEO_MODE_TOTAL: u32 = 0x02c, unordered;
        /// Horizontal sync pulse.
        VIDEO_MODE_HSYNC: u32 = 0x030, unordered;
        /// Vertical sync pixel offset.
        VIDEO_MODE_VSYNC: u32 = 0x034, unordered;
        /// Vertical sync pulse.
        VIDEO_MODE_VSYNC_VPOS: u32 = 0x038, unordered;
        /// Embedded commands and LP mode.
        COMMAND_MODE_DMA_CTRL: u32 = 0x03c, unordered;
        /// Command stream pixel format.
        COMMAND_MODE_MDP_CTRL: u32 = 0x040, unordered;
        /// DCS start and continue opcodes.
        COMMAND_MODE_MDP_DCS_CMD_CTRL: u32 = 0x044, unordered;
        /// Embedded command buffer address.
        DMA_CMD_OFFSET: u32 = 0x048, unordered;
        /// Embedded command length in bytes.
        DMA_CMD_LENGTH: u32 = 0x04c, unordered;
        /// Command FIFO watermarks.
        DMA_FIFO_CTRL: u32 = 0x050, unordered;
        /// Command stream stride, channel and packet.
        STREAM_CTRL: u32 = 0x058, array(2, 8), unordered;
        /// Stream dimensions.
        STREAM_TOTAL: u32 = 0x05c, array(2, 8), unordered;
        /// Readback and acknowledgment errors.
        ACK_ERR_STATUS: u32 = 0x068, unordered;
        /// Last sixteen bytes in reverse word order.
        RDBK_DATA: u32 = 0x06c, array(4, 4), unordered;
        /// TE and software triggers.
        TRIG_CTRL: u32 = 0x084, unordered;
        /// Submit embedded command.
        CMD_DMA_SW_TRIGGER: u32 = 0x090, unordered;
        /// Start command frame.
        CMD_MDP_SW_TRIGGER: u32 = 0x094, unordered;
        /// Video signature.
        MISR_VIDEO_CTRL: u32 = 0x0a4, unordered;
        /// Clock lane control.
        LANE_CTRL: u32 = 0x0ac, unordered;
        /// Logical lane masks.
        LANE_SWAP_CTRL: u32 = 0x0b0, unordered;
        /// Data lane zero escape errors.
        DLN0_PHY_ERR: u32 = 0x0b4, unordered;
        /// High-speed timer.
        HS_TIMER_CTRL: u32 = 0x0bc, unordered;
        /// Latched timeout sources.
        TIMEOUT_STATUS: u32 = 0x0c0, unordered;
        /// Clock pre and post.
        CLKOUT_TIMING_CTRL: u32 = 0x0c4, unordered;
        /// End of transmission.
        EOT_PACKET_CTRL: u32 = 0x0cc, unordered;
        /// Video-mode command line and schedule enable.
        DMA_SCHEDULE_CTRL: u32 = 0x100, unordered;
        /// Command-mode DMA trigger window.
        DMA_SCHEDULE_CTRL2: u32 = 0x104, unordered;
        /// Suppressed errors.
        ERR_INT_MASK0: u32 = 0x10c, unordered;
        /// Interrupt status (W1C) and enables.
        INT_CTRL: u32 = 0x110, unordered;
        /// Host software reset.
        SOFT_RESET: u32 = 0x118, unordered;
        /// Internal clocks.
        CLK_CTRL: u32 = 0x11c, unordered;
        /// PLL status.
        CLK_STATUS: u32 = 0x120, unordered;
        /// PHY reset.
        PHY_SW_RESET: u32 = 0x12c, unordered;
        /// Pattern generator DMA FIFO source.
        TPG_CTRL: u32 = 0x15c, unordered;
        /// Pattern generator command data.
        TPG_CMD_DATA: u32 = 0x17c, unordered;
        /// Idle insertion and wide bus.
        COMMAND_MODE_MDP_CTRL2: u32 = 0x1b8, unordered;
        /// Priority of the command DMA, from v2.8.
        VBIF_CTRL: u32 = 0x1cc, unordered;
        /// Readback count and clear.
        RDBK_DATA_CTRL: u32 = 0x1d4, unordered;
        /// Commit video timing.
        TIMING_FLUSH: u32 = 0x1e4, unordered;
        /// Timing double buffer mode.
        TIMING_DB_MODE: u32 = 0x1e8, unordered;
        /// Pattern FIFO clear.
        TPG_DMA_FIFO_RESET: u32 = 0x1ec, unordered;
        /// Controller revision.
        VERSION: u32 = 0x1f4, unordered;
        /// Video compression configuration.
        VIDEO_COMPRESSION: u32 = 0x2a0, unordered;
        /// Video compression slice.
        VIDEO_COMPRESSION2: u32 = 0x2a4, unordered;
        /// Command compression configuration.
        COMMAND_COMPRESSION: u32 = 0x2a8, unordered;
        /// Command compression slice.
        COMMAND_COMPRESSION2: u32 = 0x2ac, unordered;
        /// PHY isolation.
        DEBUG_CTRL: u32 = 0x2c8, unordered;
        /// Physical layer mode.
        CPHY_MODE_CTRL: u32 = 0x2d8, unordered;
        /// Split-link enable and DMA/MDP link selection.
        SPLIT_LINK: u32 = 0x330, unordered;
    }
}
hw::regs! {
    /// V3 D-PHY.
    pub map PHY {
        /// Bit and pixel clock divisions.
        CLK_CFG0: u32 = 0x010, unordered;
        /// PLL source and global clock.
        CLK_CFG1: u32 = 0x014, unordered;
        /// Global settings.
        GLBL_CTRL: u32 = 0x018, unordered;
        /// Resynchronization FIFO.
        RBUF_CTRL: u32 = 0x01c, unordered;
        /// Bias regulator.
        VREG_CTRL: u32 = 0x020, unordered;
        /// Power.
        CTRL0: u32 = 0x024, unordered;
        /// Lane override.
        CTRL2: u32 = 0x02c, unordered;
        /// Logical lanes 0 and 1.
        LANE_CFG0: u32 = 0x030, unordered;
        /// Logical lanes 2 and 3.
        LANE_CFG1: u32 = 0x034, unordered;
        /// PLL power.
        PLL_CNTRL: u32 = 0x038, unordered;
        /// Lane power.
        LANE_CTRL0: u32 = 0x098, unordered;
        /// Request ULPS.
        LANE_CTRL1: u32 = 0x09c, unordered;
        /// Exit ULPS.
        LANE_CTRL2: u32 = 0x0a0, unordered;
        /// Force stop.
        LANE_CTRL3: u32 = 0x0a4, unordered;
        /// D-PHY timing bytes.
        TIMING: u32 = 0x0ac, array(12, 4), unordered;
        /// Reference generator ready.
        PHY_STATUS: u32 = 0x0ec, unordered;
        /// Lanes outside ULPS.
        LANE_STATUS0: u32 = 0x0f4, unordered;
        /// Lane stop state.
        LANE_STATUS1: u32 = 0x0f8, unordered;
        /// First lane setting.
        LN_CFG0: u32 = 0x200, array(5, 0x80), unordered;
        /// Second lane setting.
        LN_CFG1: u32 = 0x204, array(5, 0x80), unordered;
        /// Third lane setting.
        LN_CFG2: u32 = 0x208, array(5, 0x80), unordered;
        /// Fourth lane setting.
        LN_CFG3: u32 = 0x20c, array(5, 0x80), unordered;
        /// Pin polarity.
        LN_PIN_SWAP: u32 = 0x214, array(5, 0x80), unordered;
        /// High-speed drive.
        LN_HSTX: u32 = 0x218, array(5, 0x80), unordered;
        /// Top offset.
        LN_TOP: u32 = 0x21c, array(5, 0x80), unordered;
        /// Bottom offset.
        LN_BOT: u32 = 0x220, array(5, 0x80), unordered;
        /// Low-power drive.
        LN_LPTX: u32 = 0x224, array(5, 0x80), unordered;
        /// Low-power receive.
        LN_LPRX: u32 = 0x228, array(5, 0x80), unordered;
        /// Transmit control.
        LN_DCTRL: u32 = 0x22c, array(5, 0x80), unordered;
    }
}

// linux: dsi_pll_10nm.c.
hw::regs! {
    /// 10 nm DSI PLL.
    pub map PLL {
        /// analog controls one.
        PLL_ANALOG_CONTROLS_ONE: u32 = 0x000, unordered;
        /// analog controls two.
        PLL_ANALOG_CONTROLS_TWO: u32 = 0x004, unordered;
        /// int loop settings.
        PLL_INT_LOOP_SETTINGS: u32 = 0x008, unordered;
        /// int loop settings two.
        PLL_INT_LOOP_SETTINGS_TWO: u32 = 0x00c, unordered;
        /// analog controls three.
        PLL_ANALOG_CONTROLS_THREE: u32 = 0x010, unordered;
        /// analog controls four.
        PLL_ANALOG_CONTROLS_FOUR: u32 = 0x014, unordered;
        /// int loop controls.
        PLL_INT_LOOP_CONTROLS: u32 = 0x018, unordered;
        /// dsm divider.
        PLL_DSM_DIVIDER: u32 = 0x01c, unordered;
        /// feedback divider.
        PLL_FEEDBACK_DIVIDER: u32 = 0x020, unordered;
        /// system muxes.
        PLL_SYSTEM_MUXES: u32 = 0x024, unordered;
        /// freq update control overrides.
        PLL_FREQ_UPDATE_CONTROL_OVERRIDES: u32 = 0x028, unordered;
        /// cmode.
        PLL_CMODE: u32 = 0x02c, unordered;
        /// calibration settings.
        PLL_CALIBRATION_SETTINGS: u32 = 0x030, unordered;
        /// band sel cal timer low.
        PLL_BAND_SEL_CAL_TIMER_LOW: u32 = 0x034, unordered;
        /// band sel cal timer high.
        PLL_BAND_SEL_CAL_TIMER_HIGH: u32 = 0x038, unordered;
        /// band sel cal settings.
        PLL_BAND_SEL_CAL_SETTINGS: u32 = 0x03c, unordered;
        /// band sel min.
        PLL_BAND_SEL_MIN: u32 = 0x040, unordered;
        /// band sel max.
        PLL_BAND_SEL_MAX: u32 = 0x044, unordered;
        /// band sel pfilt.
        PLL_BAND_SEL_PFILT: u32 = 0x048, unordered;
        /// band sel ifilt.
        PLL_BAND_SEL_IFILT: u32 = 0x04c, unordered;
        /// band sel cal settings two.
        PLL_BAND_SEL_CAL_SETTINGS_TWO: u32 = 0x050, unordered;
        /// band sel cal settings three.
        PLL_BAND_SEL_CAL_SETTINGS_THREE: u32 = 0x054, unordered;
        /// band sel cal settings four.
        PLL_BAND_SEL_CAL_SETTINGS_FOUR: u32 = 0x058, unordered;
        /// band sel icode high.
        PLL_BAND_SEL_ICODE_HIGH: u32 = 0x05c, unordered;
        /// band sel icode low.
        PLL_BAND_SEL_ICODE_LOW: u32 = 0x060, unordered;
        /// freq detect settings one.
        PLL_FREQ_DETECT_SETTINGS_ONE: u32 = 0x064, unordered;
        /// pfilt.
        PLL_PFILT: u32 = 0x07c, unordered;
        /// ifilt.
        PLL_IFILT: u32 = 0x080, unordered;
        /// gain.
        PLL_GAIN: u32 = 0x084, unordered;
        /// icode low.
        PLL_ICODE_LOW: u32 = 0x088, unordered;
        /// icode high.
        PLL_ICODE_HIGH: u32 = 0x08c, unordered;
        /// lockdet.
        PLL_LOCKDET: u32 = 0x090, unordered;
        /// outdiv.
        PLL_OUTDIV: u32 = 0x094, unordered;
        /// fastlock control.
        PLL_FASTLOCK_CONTROL: u32 = 0x098, unordered;
        /// pass out override one.
        PLL_PASS_OUT_OVERRIDE_ONE: u32 = 0x09c, unordered;
        /// pass out override two.
        PLL_PASS_OUT_OVERRIDE_TWO: u32 = 0x0a0, unordered;
        /// core override.
        PLL_CORE_OVERRIDE: u32 = 0x0a4, unordered;
        /// core input override.
        PLL_CORE_INPUT_OVERRIDE: u32 = 0x0a8, unordered;
        /// rate change.
        PLL_RATE_CHANGE: u32 = 0x0ac, unordered;
        /// digital timers.
        PLL_DIGITAL_TIMERS: u32 = 0x0b0, unordered;
        /// digital timers two.
        PLL_DIGITAL_TIMERS_TWO: u32 = 0x0b4, unordered;
        /// dec frac muxes.
        PLL_DEC_FRAC_MUXES: u32 = 0x0c8, unordered;
        /// decimal div start 1.
        PLL_DECIMAL_DIV_START_1: u32 = 0x0cc, unordered;
        /// frac div start low 1.
        PLL_FRAC_DIV_START_LOW_1: u32 = 0x0d0, unordered;
        /// frac div start mid 1.
        PLL_FRAC_DIV_START_MID_1: u32 = 0x0d4, unordered;
        /// frac div start high 1.
        PLL_FRAC_DIV_START_HIGH_1: u32 = 0x0d8, unordered;
        /// mash control.
        PLL_MASH_CONTROL: u32 = 0x0ec, unordered;
        /// ssc mux control.
        PLL_SSC_MUX_CONTROL: u32 = 0x108, unordered;
        /// ssc stepsize low 1.
        PLL_SSC_STEPSIZE_LOW_1: u32 = 0x10c, unordered;
        /// ssc stepsize high 1.
        PLL_SSC_STEPSIZE_HIGH_1: u32 = 0x110, unordered;
        /// ssc div per low 1.
        PLL_SSC_DIV_PER_LOW_1: u32 = 0x114, unordered;
        /// ssc div per high 1.
        PLL_SSC_DIV_PER_HIGH_1: u32 = 0x118, unordered;
        /// ssc div adjper low 1.
        PLL_SSC_DIV_ADJPER_LOW_1: u32 = 0x11c, unordered;
        /// ssc div adjper high 1.
        PLL_SSC_DIV_ADJPER_HIGH_1: u32 = 0x120, unordered;
        /// ssc control.
        PLL_SSC_CONTROL: u32 = 0x13c, unordered;
        /// outdiv rate.
        PLL_OUTDIV_RATE: u32 = 0x140, unordered;
        /// lockdet rate 1.
        PLL_LOCKDET_RATE_1: u32 = 0x144, unordered;
        /// prop gain rate 1.
        PLL_PROP_GAIN_RATE_1: u32 = 0x14c, unordered;
        /// band set rate 1.
        PLL_BAND_SET_RATE_1: u32 = 0x154, unordered;
        /// int gain ifilt band 1.
        PLL_INT_GAIN_IFILT_BAND_1: u32 = 0x15c, unordered;
        /// fl int gain pfilt band 1.
        PLL_FL_INT_GAIN_PFILT_BAND_1: u32 = 0x164, unordered;
        /// fastlock en band.
        PLL_FASTLOCK_EN_BAND: u32 = 0x16c, unordered;
        /// freq tune accum init low.
        PLL_FREQ_TUNE_ACCUM_INIT_LOW: u32 = 0x170, unordered;
        /// freq tune accum init mid.
        PLL_FREQ_TUNE_ACCUM_INIT_MID: u32 = 0x174, unordered;
        /// freq tune accum init high.
        PLL_FREQ_TUNE_ACCUM_INIT_HIGH: u32 = 0x178, unordered;
        /// freq tune accum init mux.
        PLL_FREQ_TUNE_ACCUM_INIT_MUX: u32 = 0x17c, unordered;
        /// lock override.
        PLL_LOCK_OVERRIDE: u32 = 0x180, unordered;
        /// lock delay.
        PLL_LOCK_DELAY: u32 = 0x184, unordered;
        /// lock min delay.
        PLL_LOCK_MIN_DELAY: u32 = 0x188, unordered;
        /// clock inverters.
        PLL_CLOCK_INVERTERS: u32 = 0x18c, unordered;
        /// spare and jpc overrides.
        PLL_SPARE_AND_JPC_OVERRIDES: u32 = 0x190, unordered;
        /// bias control 1.
        PLL_BIAS_CONTROL_1: u32 = 0x194, unordered;
        /// bias control 2.
        PLL_BIAS_CONTROL_2: u32 = 0x198, unordered;
        /// alog obsv bus ctrl 1.
        PLL_ALOG_OBSV_BUS_CTRL_1: u32 = 0x19c, unordered;
        /// common status one.
        PLL_COMMON_STATUS_ONE: u32 = 0x1a0, unordered;
    }
}
