//! DECON, window and shared sub-block offsets in cal_9865/regs-decon.h.
hw::regs! {
    /// Per-controller registers.
    pub map MAIN {
        /// Revision.
        DECON_VERSION: u32 = 0x000, unordered;
        /// Displayed frames.
        FRAME_COUNT: u32 = 0x004, unordered;
        /// Start, run status, operating mode and reset.
        GLOBAL_CON: u32 = 0x020, unordered;
        /// Frame trigger.
        TRIG_CON: u32 = 0x030, unordered;
        /// TE event count.
        HW_TE_CNT: u32 = 0x038, unordered;
        /// Request shadow register transfer.
        SHD_REG_UP_REQ: u32 = 0x050, unordered;
        /// Interrupt enables.
        DECON_INT_EN: u32 = 0x060, unordered;
        /// Extended interrupt enables.
        DECON_INT_EN_EXTRA: u32 = 0x064, unordered;
        /// Frame and dimming events, W1C.
        DECON_INT_PEND: u32 = 0x070, unordered;
        /// Resource conflicts and timeout, W1C.
        DECON_INT_PEND_EXTRA: u32 = 0x074, unordered;
        /// Resource owner status.
        RSC_STATUS_0: u32 = 0x100, array(12, 4), unordered;
        /// Compression, enhancement and endpoint.
        DATA_PATH_CON_0: u32 = 0x200, unordered;
        /// Concurrent writeback routing.
        DATA_PATH_CON_1: u32 = 0x204, unordered;
        /// Mixer dimensions.
        BLD_BG_IMG_SIZE_PRI: u32 = 0x220, unordered;
        /// Dual-DSI splitter dimensions.
        OF_SPLIT_SIZE: u32 = 0x280, unordered;
        /// Dual-DSI boundary.
        OF_SPLIT_IDX: u32 = 0x284, unordered;
        /// Primary FIFO dimensions.
        OF_SIZE_0: u32 = 0x290, unordered;
        /// Secondary FIFO width.
        OF_SIZE_1: u32 = 0x294, unordered;
        /// Compressed slice size.
        OF_SIZE_2: u32 = 0x298, unordered;
        /// FIFO threshold type.
        OF_TH_TYPE: u32 = 0x29c, unordered;
        /// Output component order.
        OF_PIXEL_ORDER: u32 = 0x2a0, unordered;
        /// FIFO occupancy.
        OF_LEVEL: u32 = 0x2b0, unordered;
        /// Urgent read and write requests.
        OF_URGENT_EN: u32 = 0x2c0, unordered;
        /// Read thresholds.
        OF_RD_URGENT_0: u32 = 0x2c4, unordered;
        /// Read wait.
        OF_RD_URGENT_1: u32 = 0x2c8, unordered;
        /// Write thresholds.
        OF_WR_URGENT_0: u32 = 0x2cc, unordered;
        /// Dynamic threshold enable.
        OF_DTA_CONTROL: u32 = 0x2d0, unordered;
        /// Dynamic thresholds.
        OF_DTA_THRESHOLD: u32 = 0x2d4, unordered;
        /// Primary FIFO allocation.
        SRAM_EN_OF_PRI_0: u32 = 0x300, array(5, 4), unordered;
        /// Concurrent writeback FIFO allocation.
        SRAM_EN_OF_SEC_0: u32 = 0x320, array(5, 4), unordered;
        /// Early wake enable.
        EWR_CON: u32 = 0x400, unordered;
        /// Early wake cycles.
        EWR_TIMER: u32 = 0x404, unordered;
        /// PLL sleep gating.
        PLL_SLEEP_CON: u32 = 0x410, unordered;
    }
}
hw::regs! {
    /// Shared clock control window.
    pub map CLOCK {
        /// Clock gates and PLL request.
        CLOCK_CON: u32 = 0x000, unordered;
    }
}
hw::regs! {
    /// Shared mixer windows.
    pub map WIN {
        /// Plane alpha and blend function.
        WIN_FUNC_CON_0: u32 = 0x004, array(14, 0x1000), unordered;
        /// Color and alpha coefficients.
        WIN_FUNC_CON_1: u32 = 0x008, array(14, 0x1000), unordered;
        /// Inclusive top left.
        WIN_START_POSITION: u32 = 0x00c, array(14, 0x1000), unordered;
        /// Inclusive bottom right.
        WIN_END_POSITION: u32 = 0x010, array(14, 0x1000), unordered;
        /// Solid color alpha and red.
        WIN_COLORMAP_0: u32 = 0x014, array(14, 0x1000), unordered;
        /// Solid color green and blue.
        WIN_COLORMAP_1: u32 = 0x018, array(14, 0x1000), unordered;
        /// Start line.
        WIN_START_TIME_CON: u32 = 0x01c, array(14, 0x1000), unordered;
    }
}
hw::regs! {
    /// Per-controller window enables.
    pub map WINCON {
        /// Source channel, map color and window enable.
        CON_WIN: u32 = 0x000, array(14, 0x1000), unordered;
    }
}
hw::regs! {
    /// Shared DSC and interface windows.
    pub map SUB {
        /// Byte ordering, flatness and slice mode.
        DSC_CONTROL1: u32 = 0x004, array(3, 0x1000), unordered;
        /// Last group size and groups per line.
        DSC_CONTROL3: u32 = 0x00c, array(3, 0x1000), unordered;
        /// First 88 bytes of the encoder PPS.
        DSC_PPS00_03: u32 = 0x040, array(22, 4), unordered;
        /// FIFO feeding a DSI host.
        DSIMIF_SEL: u32 = 0x8000, array(2, 0x1000), unordered;
        /// CRC enable.
        DSIMIF_CRC_CON: u32 = 0x8080, array(2, 0x1000), unordered;
        /// Red CRC.
        DSIMIF_CRC_DATA_R: u32 = 0x8084, array(2, 0x1000), unordered;
        /// Green CRC.
        DSIMIF_CRC_DATA_G: u32 = 0x8088, array(2, 0x1000), unordered;
        /// Blue CRC.
        DSIMIF_CRC_DATA_B: u32 = 0x808c, array(2, 0x1000), unordered;
        /// FIFO feeding a DisplayPort interface.
        DPIF_SEL: u32 = 0xc000, array(2, 0x1000), unordered;
        /// DP CRC enable.
        DPIF_CRC_CON: u32 = 0xc080, array(2, 0x1000), unordered;
        /// DP red CRC.
        DPIF_CRC_DATA_R: u32 = 0xc084, array(2, 0x1000), unordered;
        /// DP green CRC.
        DPIF_CRC_DATA_G: u32 = 0xc088, array(2, 0x1000), unordered;
        /// DP blue CRC.
        DPIF_CRC_DATA_B: u32 = 0xc08c, array(2, 0x1000), unordered;
    }
}
/// Software reset.
pub const GLOBAL_CON_SRESET: u32 = 1 << 28;
/// Ten-bit mixing.
pub const GLOBAL_CON_TEN_BPC_MODE_F: u32 = 1 << 20;
/// Command mode.
pub const GLOBAL_CON_OPERATION_MODE_CMD_F: u32 = 1 << 8;
/// Idle.
pub const GLOBAL_CON_IDLE_STATUS: u32 = 1 << 5;
/// Running.
pub const GLOBAL_CON_RUN_STATUS: u32 = 1 << 4;
/// Master enable.
pub const GLOBAL_CON_DECON_EN: u32 = 2;
/// Per-frame enable.
pub const GLOBAL_CON_DECON_EN_F: u32 = 1;
/// Hold hardware trigger.
pub const HW_TRIG_MASK_DECON: u32 = 1 << 4;
/// Accept TE.
pub const HW_TRIG_EN: u32 = 1;
/// Software trigger.
pub const SW_TRIG_EN: u32 = 1 << 8;
/// Detect software trigger.
pub const SW_TRIG_DET_EN: u32 = 2;
/// Latch mixer.
pub const SHD_REG_UP_REQ_GLOBAL: u32 = 1 << 31;
/// Latch gamut coefficients.
pub const SHD_REG_UP_REQ_DQE_CGC: u32 = 1 << 26;
/// Latch histogram region.
pub const SHD_REG_UP_REQ_DQE_ROI: u32 = 1 << 25;
/// Latch display quality settings.
pub const SHD_REG_UP_REQ_DQE: u32 = 1 << 24;
/// Latch compression.
pub const SHD_REG_UP_REQ_CMP: u32 = 1 << 20;
/// All mixer windows.
pub const SHD_REG_UP_REQ_FOR_DECON: u32 = 0x3fff;
/// Dimming complete.
pub const INT_PEND_DQE_DIMMING_END: u32 = 1 << 21;
/// Dimming started.
pub const INT_PEND_DQE_DIMMING_START: u32 = 1 << 20;
/// Frame complete.
pub const INT_PEND_FRAME_DONE: u32 = 1 << 13;
/// Frame start.
pub const INT_PEND_FRAME_START: u32 = 1 << 12;
/// Extended IRQ.
pub const INT_PEND_EXTRA: u32 = 1 << 4;
/// Resource contention.
pub const INT_PEND_RESOURCE_CONFLICT: u32 = 1 << 4;
/// Hardware timeout.
pub const INT_PEND_TIME_OUT: u32 = 1;
/// Window enabled.
pub const WIN_EN_F: u32 = 1;
/// Source override.
pub const WIN_MAPCOLOR_EN_F: u32 = 2;
/// Hold PLL active.
pub const CLOCK_CON_QACTIVE_PLL_ON: u32 = 1 << 28;

// The V4 revision shifts matrix and degamma by 0x800, dither,
// regamma and histogram by 0x400. See cal_common/dqe_cal.h.
hw::regs! {
    /// Display quality engine V4.
    pub map DQE {
        /// Image size.
        DQE_TOP_IMG_SIZE: u32 = 0x0004, unordered;
        /// Frame size.
        DQE_TOP_FRM_SIZE: u32 = 0x0008, unordered;
        /// Pixel count.
        DQE_TOP_FRM_PXL_NUM: u32 = 0x000c, unordered;
        /// Partial origin.
        DQE_TOP_PARTIAL_START: u32 = 0x0010, unordered;
        /// Partial control.
        DQE_TOP_PARTIAL_CON: u32 = 0x0014, unordered;
        /// Low-power handoff.
        DQE_TOP_LPD_MODE_CONTROL: u32 = 0x0018, unordered;
        /// Saved ATC state.
        DQE_TOP_LPD_ATC_CON: u32 = 0x001c, array(45, 4), unordered;
        /// DQE version.
        DQE_TOP_VER: u32 = 0x00fc, unordered;
        /// Adaptive tone control.
        DQE_ATC_CONTROL: u32 = 0x0400, unordered;
        /// Contrast gains.
        DQE_ATC_GAIN: u32 = 0x0404, unordered;
        /// Local weights.
        DQE_ATC_WEIGHT: u32 = 0x0408, unordered;
        /// Contrast mode.
        DQE_ATC_CTMODE: u32 = 0x040c, unordered;
        /// Postprocessing.
        DQE_ATC_PPEN: u32 = 0x0410, unordered;
        /// Dynamic range.
        DQE_ATC_TDRMINMAX: u32 = 0x0414, unordered;
        /// Ambient input.
        DQE_ATC_AMBIENT_LIGHT: u32 = 0x0418, unordered;
        /// Backlight input.
        DQE_ATC_BACK_LIGHT: u32 = 0x041c, unordered;
        /// Dimming step.
        DQE_ATC_DSTEP: u32 = 0x0420, unordered;
        /// Scaling.
        DQE_ATC_SCALE_MODE: u32 = 0x0424, unordered;
        /// Thresholds.
        DQE_ATC_THRESHOLD: u32 = 0x0428, unordered;
        /// Gain bounds.
        DQE_ATC_GAIN_LIMIT: u32 = 0x042c, unordered;
        /// Dimming status.
        DQE_ATC_DIMMING_DONE_INTR: u32 = 0x0430, unordered;
        /// Primary inverse grid.
        DQE_ATC_PARTIAL_IBSI_P1: u32 = 0x0434, unordered;
        /// Secondary inverse grid.
        DQE_ATC_PARTIAL_IBSI_P2: u32 = 0x043c, unordered;
        /// Dimming ratio.
        DQE_ATC_DIMMING_CONTROL: u32 = 0x0440, unordered;
        /// Global tone.
        DQE_ATC_GT_CONTROL: u32 = 0x0444, unordered;
        /// Cumulative histogram scaling.
        DQE_ATC_CDF_DIV: u32 = 0x0448, unordered;
        /// Equalization lower bounds.
        DQE_ATC_HE_CLIP_MIN: u32 = 0x044c, array(4, 4), unordered;
        /// Equalization upper bounds.
        DQE_ATC_HE_CLIP_MAX: u32 = 0x045c, array(4, 4), unordered;
        /// Gamma-space matrix.
        DQE_GAMMA_MATRIX_CON: u32 = 0x1400, unordered;
        /// Gamma-space coefficients.
        DQE_GAMMA_MATRIX_COEFF0: u32 = 0x1404, array(5, 4), unordered;
        /// Gamma-space offsets.
        DQE_GAMMA_MATRIX_OFFSET0: u32 = 0x1418, array(2, 4), unordered;
        /// Input curve control.
        DQE_DEGAMMA_CON: u32 = 0x1800, unordered;
        /// Input thresholds.
        DQE_DEGAMMA_POSX: u32 = 0x1804, array(17, 4), unordered;
        /// Input samples.
        DQE_DEGAMMA_POSY: u32 = 0x1848, array(17, 4), unordered;
        /// Linear matrix.
        DQE_LINEAR_MATRIX_CON: u32 = 0x1c00, unordered;
        /// Linear coefficients.
        DQE_LINEAR_MATRIX_COEFF0: u32 = 0x1c04, array(5, 4), unordered;
        /// Linear offsets.
        DQE_LINEAR_MATRIX_OFFSET0: u32 = 0x1c18, array(2, 4), unordered;
        /// Output curves, set zero.
        DQE_REGAMMA0_CON: u32 = 0x2400, unordered;
        /// Packed output component tables.
        DQE_REGAMMA0_LUT: u32 = 0x2404, array(102, 4), unordered;
        /// Gamut dithering.
        DQE_CGC_DITHER: u32 = 0x2800, unordered;
        /// Display dithering.
        DQE_DISP_DITHER: u32 = 0x2c00, unordered;
        /// Round corner mask.
        DQE_RCD: u32 = 0x3000, unordered;
        /// Histogram enable and source.
        DQE_HIST: u32 = 0x3400, array(4, 0x600), unordered;
        /// Histogram dimensions.
        DQE_HIST_SIZE: u32 = 0x3404, array(4, 0x600), unordered;
        /// Histogram origin.
        DQE_HIST_START: u32 = 0x3408, array(4, 0x600), unordered;
        /// Green and red weights.
        DQE_HIST_WEIGHT_0: u32 = 0x340c, array(4, 0x600), unordered;
        /// Blue weight.
        DQE_HIST_WEIGHT_1: u32 = 0x3410, array(4, 0x600), unordered;
        /// Histogram threshold.
        DQE_HIST_THRESH: u32 = 0x3414, array(4, 0x600), unordered;
        /// Exclusion dimensions.
        DQE_HIST_BLOCK_SIZE: u32 = 0x3418, array(4, 0x600), unordered;
        /// Exclusion origin.
        DQE_HIST_BLOCK_START: u32 = 0x341c, array(4, 0x600), unordered;
        /// Packed histogram bins.
        DQE_HIST_BIN: u32 = 0x3800, array(128, 4), unordered;
        /// Output curves, set one.
        DQE_REGAMMA1_CON: u32 = 0x4c00, unordered;
        /// Output component tables, set one.
        DQE_REGAMMA1_LUT: u32 = 0x4c04, array(102, 4), unordered;
        /// Output curves, set two.
        DQE_REGAMMA2_CON: u32 = 0x5000, unordered;
        /// Output component tables, set two.
        DQE_REGAMMA2_LUT: u32 = 0x5004, array(102, 4), unordered;
    }
}
hw::regs! {
    /// Color gamut control.
    pub map CGC {
        /// Gamut control and DMA request.
        DQE_CGC_CON: u32 = 0x0000, unordered;
        /// Red vertex pairs.
        DQE_CGC_LUT_R: u32 = 0x1000, array(2457, 4), unordered;
        /// Green vertex pairs.
        DQE_CGC_LUT_G: u32 = 0x4000, array(2457, 4), unordered;
        /// Blue vertex pairs.
        DQE_CGC_LUT_B: u32 = 0x7000, array(2457, 4), unordered;
    }
}
hw::regs! {
    /// DMA for gamut table upload.
    pub map CGC_DMA {
        /// Start table upload.
        CGC_ENABLE: u32 = 0x000, unordered;
        /// DMA interrupt control and W1C status.
        CGC_IRQ: u32 = 0x004, unordered;
        /// Set zero enable.
        CGC_IN_CTRL_1: u32 = 0x00c, unordered;
        /// Interleaved R, G, B table.
        CGC_BASE_ADDR_SET_0: u32 = 0x040, unordered;
        /// Deadlock counter.
        CGC_DEADLOCK_CTRL: u32 = 0x100, unordered;
    }
}
