//! Register maps from dp_reg.h, dp_pll_3nm.c and dp_catalog.h.
//!
//! [`DP`] starts at 0x9ad2000 and holds the blocks that Linux maps as
//! dp_ahb, dp_aux, dp_link and dp_p0. [`PHY`] starts at 0x88eb000 and holds
//! dp_pll, dp_ln_tx0, dp_ln_tx1 and dp_phy.
/// Distance between the two lane pairs.
pub const PAIR: usize = 0x400;
hw::regs! {
    /// Controller, one stream.
    pub map DP {
        /// Controller revision.
        DP_HW_VERSION: u32 = 0x0000, unordered;
        /// Controller reset, bit 0.
        DP_SW_RESET: u32 = 0x0010, unordered;
        /// PHY reset lines.
        DP_PHY_CTRL: u32 = 0x0014, unordered;
        /// AUX completion.
        DP_INTR_STATUS: u32 = 0x0020, unordered;
        /// Main link events.
        DP_INTR_STATUS2: u32 = 0x0024, unordered;
        /// Second stream and packet events.
        DP_INTR_STATUS3: u32 = 0x0028, unordered;
        /// Multi-stream events.
        DP_INTR_STATUS5: u32 = 0x0034, unordered;
        /// Backpressure events.
        DP_INTR_STATUS6: u32 = 0x0038, unordered;
        /// Hotplug detector enable.
        DP_DP_HPD_CTRL: u32 = 0x0200, unordered;
        /// Hotplug events and line state.
        DP_DP_HPD_INT_STATUS: u32 = 0x0204, unordered;
        /// Hotplug acknowledge.
        DP_DP_HPD_INT_ACK: u32 = 0x0208, unordered;
        /// Hotplug interrupt enable.
        DP_DP_HPD_INT_MASK: u32 = 0x020c, unordered;
        /// Hotplug time base.
        DP_DP_HPD_REFTIMER: u32 = 0x0218, unordered;
        /// Connect and unplug times.
        DP_DP_HPD_EVENT_TIME_0: u32 = 0x021c, unordered;
        /// Pulse times.
        DP_DP_HPD_EVENT_TIME_1: u32 = 0x0220, unordered;
        /// AUX enable and reset.
        DP_AUX_CTRL: u32 = 0x0230, unordered;
        /// AUX FIFO port.
        DP_AUX_DATA: u32 = 0x0234, unordered;
        /// AUX transaction type and start.
        DP_AUX_TRANS_CTRL: u32 = 0x0238, unordered;
        /// AUX reply timeout.
        DP_TIMEOUT_COUNT: u32 = 0x023c, unordered;
        /// AUX limits.
        DP_AUX_LIMITS: u32 = 0x0240, unordered;
        /// Main link enable, reset and options.
        DP_MAINLINK_CTRL: u32 = 0x1000, unordered;
        /// Requested link state.
        DP_STATE_CTRL: u32 = 0x1004, unordered;
        /// Lanes, depth and framing.
        DP_CONFIGURATION_CTRL: u32 = 0x1008, unordered;
        /// Stream clock numerator.
        DP_SOFTWARE_MVID: u32 = 0x1010, unordered;
        /// Stream clock denominator.
        DP_SOFTWARE_NVID: u32 = 0x1018, unordered;
        /// Raster totals.
        DP_TOTAL_HOR_VER: u32 = 0x101c, unordered;
        /// Active start from sync.
        DP_START_HOR_VER_FROM_SYNC: u32 = 0x1020, unordered;
        /// Sync widths and polarity.
        DP_HSYNC_VSYNC_WIDTH_POLARITY: u32 = 0x1024, unordered;
        /// Active size.
        DP_ACTIVE_HOR_VER: u32 = 0x1028, unordered;
        /// Main stream attribute bytes.
        DP_MISC1_MISC0: u32 = 0x102c, unordered;
        /// Valid symbols and start delay.
        DP_VALID_BOUNDARY: u32 = 0x1030, unordered;
        /// Alternation of valid symbol counts.
        DP_VALID_BOUNDARY_2: u32 = 0x1034, unordered;
        /// Lane order.
        DP_LOGICAL2PHYSICAL_LANE_MAPPING: u32 = 0x1038, unordered;
        /// Link ready and transmitted patterns.
        DP_MAINLINK_READY: u32 = 0x1040, unordered;
        /// FIFO exit level.
        DP_MAINLINK_LEVELS: u32 = 0x1044, unordered;
        /// Transfer unit size.
        DP_TU: u32 = 0x104c, unordered;
        /// Compressed stream options.
        DP_COMPRESSION_MODE_CTRL: u32 = 0x1180, unordered;
        /// Pixel clock domain.
        MMSS_DP_TIMING_ENGINE_EN: u32 = 0x2010, unordered;
        /// Two pixels per clock.
        MMSS_DP_INTF_CONFIG: u32 = 0x2014, unordered;
        /// Compressed pixel pacing.
        MMSS_DP_DSC_DTO: u32 = 0x207c, unordered;
        /// Clock crossing.
        MMSS_DP_ASYNC_FIFO_CONFIG: u32 = 0x2088, unordered;
    }
}
hw::regs! {
    /// Display half of the combo PHY.
    pub map PHY {
        /// High-speed clock divider.
        QSERDES_COM_HSCLK_SEL_1: u32 = 0x003c, unordered;
        /// VCO calibration target low.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE1_MODE0: u32 = 0x0058, unordered;
        /// VCO calibration target high.
        QSERDES_COM_BIN_VCOCAL_CMP_CODE2_MODE0: u32 = 0x005c, unordered;
        /// Charge pump.
        QSERDES_COM_CP_CTRL_MODE0: u32 = 0x0070, unordered;
        /// Loop filter resistor.
        QSERDES_COM_PLL_RCTRL_MODE0: u32 = 0x0074, unordered;
        /// Loop filter capacitor.
        QSERDES_COM_PLL_CCTRL_MODE0: u32 = 0x0078, unordered;
        /// Core clock divider.
        QSERDES_COM_CORECLK_DIV_MODE0: u32 = 0x007c, unordered;
        /// Lock count low.
        QSERDES_COM_LOCK_CMP1_MODE0: u32 = 0x0080, unordered;
        /// Lock count high.
        QSERDES_COM_LOCK_CMP2_MODE0: u32 = 0x0084, unordered;
        /// Feedback divider.
        QSERDES_COM_DEC_START_MODE0: u32 = 0x0088, unordered;
        /// Feedback fraction low.
        QSERDES_COM_DIV_FRAC_START1_MODE0: u32 = 0x0090, unordered;
        /// Feedback fraction middle.
        QSERDES_COM_DIV_FRAC_START2_MODE0: u32 = 0x0094, unordered;
        /// Feedback fraction high.
        QSERDES_COM_DIV_FRAC_START3_MODE0: u32 = 0x0098, unordered;
        /// Integral gain low.
        QSERDES_COM_INTEGLOOP_GAIN0_MODE0: u32 = 0x00a0, unordered;
        /// Integral gain high.
        QSERDES_COM_INTEGLOOP_GAIN1_MODE0: u32 = 0x00a4, unordered;
        /// Bandgap settling.
        QSERDES_COM_BG_TIMER: u32 = 0x00bc, unordered;
        /// Bias and clock buffers.
        QSERDES_COM_BIAS_EN_CLKBUFLR_EN: u32 = 0x00dc, unordered;
        /// Clock enables.
        QSERDES_COM_CLK_ENABLE1: u32 = 0x00e0, unordered;
        /// Reference path.
        QSERDES_COM_SYS_CLK_CTRL: u32 = 0x00e4, unordered;
        /// Reference buffer.
        QSERDES_COM_SYSCLK_BUF_ENABLE: u32 = 0x00e8, unordered;
        /// VCO current.
        QSERDES_COM_PLL_IVCO: u32 = 0x00f4, unordered;
        /// Reference selection.
        QSERDES_COM_SYSCLK_EN_SEL: u32 = 0x0110, unordered;
        /// PLL start.
        QSERDES_COM_RESETSM_CNTRL: u32 = 0x0118, unordered;
        /// Lock detector.
        QSERDES_COM_LOCK_CMP_EN: u32 = 0x0120, unordered;
        /// VCO tuning.
        QSERDES_COM_VCO_TUNE_CTRL: u32 = 0x013c, unordered;
        /// VCO tuning map.
        QSERDES_COM_VCO_TUNE_MAP: u32 = 0x0140, unordered;
        /// Clock selection.
        QSERDES_COM_CLK_SEL: u32 = 0x0164, unordered;
        /// Core clock enable.
        QSERDES_COM_CORE_CLK_EN: u32 = 0x0170, unordered;
        /// Common options.
        QSERDES_COM_CMN_CONFIG_1: u32 = 0x0174, unordered;
        /// Low-voltage clocks.
        QSERDES_COM_SVS_MODE_CLK_SEL: u32 = 0x017c, unordered;
        /// Frequency found, bit 0, and locked, bit 1.
        QSERDES_COM_CMN_STATUS: u32 = 0x02c8, unordered;
        /// PLL core ready, bit 0.
        QSERDES_COM_C_READY_STATUS: u32 = 0x02f0, unordered;
        /// Clock buffers.
        TXN_CLKBUF_ENABLE: u32 = 0x0408, array(2, 0x400), unordered;
        /// Pre-emphasis.
        TXN_TX_EMP_POST1_LVL: u32 = 0x040c, array(2, 0x400), unordered;
        /// Swing.
        TXN_TX_DRV_LVL: u32 = 0x0414, array(2, 0x400), unordered;
        /// Lane synchronization.
        TXN_RESET_TSYNC_EN: u32 = 0x041c, array(2, 0x400), unordered;
        /// Supply boost.
        TXN_PRE_STALL_LDO_BOOST_EN: u32 = 0x0420, array(2, 0x400), unordered;
        /// Rate band.
        TXN_TX_BAND: u32 = 0x0424, array(2, 0x400), unordered;
        /// Parallel interface.
        TXN_INTERFACE_SELECT: u32 = 0x042c, array(2, 0x400), unordered;
        /// Transmit resistor offset.
        TXN_RES_CODE_LANE_OFFSET_TX: u32 = 0x043c, array(2, 0x400), unordered;
        /// Receive resistor offset.
        TXN_RES_CODE_LANE_OFFSET_RX: u32 = 0x0440, array(2, 0x400), unordered;
        /// Lane bias.
        TXN_TRANSCEIVER_BIAS_EN: u32 = 0x0454, array(2, 0x400), unordered;
        /// Lane drivers.
        TXN_HIGHZ_DRVR_EN: u32 = 0x0458, array(2, 0x400), unordered;
        /// Polarity.
        TXN_TX_POL_INV: u32 = 0x045c, array(2, 0x400), unordered;
        /// Receiver detection.
        TXN_PARRATE_REC_DETECT_IDLE_EN: u32 = 0x0460, array(2, 0x400), unordered;
        /// Driver emphasis enable.
        DP_TRAN_DRVR_EMP_EN: u32 = 0x04c0, array(2, 0x400), unordered;
        /// Interface mode.
        DP_TX_INTERFACE_MODE: u32 = 0x04c4, array(2, 0x400), unordered;
        /// Revision, least significant byte first.
        DP_PHY_REVISION_ID: u32 = 0x0c00, array(4, 4), unordered;
        /// Lane start sequence.
        DP_PHY_CFG: u32 = 0x0c10, unordered;
        /// Clock options.
        DP_PHY_CFG_1: u32 = 0x0c14, unordered;
        /// Power-down control.
        DP_PHY_PD_CTL: u32 = 0x0c18, unordered;
        /// Lane orientation.
        DP_PHY_MODE: u32 = 0x0c1c, unordered;
        /// Analog AUX settings.
        DP_PHY_AUX_CFG: u32 = 0x0c20, array(10, 4), unordered;
        /// AUX error enable.
        DP_PHY_AUX_INTERRUPT_MASK: u32 = 0x0c54, unordered;
        /// AUX error clear.
        DP_PHY_AUX_INTERRUPT_CLEAR: u32 = 0x0c58, unordered;
        /// Pixel clock divider.
        DP_PHY_VCO_DIV: u32 = 0x0c70, unordered;
        /// First lane pair.
        DP_PHY_TX0_TX1_LANE_CTL: u32 = 0x0c78, unordered;
        /// Second lane pair.
        DP_PHY_TX2_TX3_LANE_CTL: u32 = 0x0c9c, unordered;
        /// Lane count and orientation, kept by software.
        DP_PHY_SPARE0: u32 = 0x0cc8, unordered;
        /// AUX errors.
        DP_PHY_AUX_INTERRUPT_STATUS: u32 = 0x0ce0, unordered;
        /// Lanes synchronized, bit 0, and ready, bit 1.
        DP_PHY_STATUS: u32 = 0x0ce4, unordered;
    }
}
hw::regs! {
    /// Common block shared with USB, at 0x88e8000.
    pub map COM {
        /// USB, bit 0, and display, bit 1.
        USB3_DP_COM_PHY_MODE_CTRL: u32 = 0x00, unordered;
        /// Common reset.
        USB3_DP_COM_SW_RESET: u32 = 0x04, unordered;
        /// Power up.
        USB3_DP_COM_POWER_DOWN_CTRL: u32 = 0x08, unordered;
        /// Software interface.
        USB3_DP_COM_SWI_CTRL: u32 = 0x0c, unordered;
        /// Plug orientation.
        USB3_DP_COM_TYPEC_CTRL: u32 = 0x10, unordered;
        /// Reset overrides.
        USB3_DP_COM_RESET_OVRD_CTRL: u32 = 0x1c, unordered;
    }
}
