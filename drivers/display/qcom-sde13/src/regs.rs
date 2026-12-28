//! SDE 13.0 block layout from canoe-sde-common.dtsi and sde_hw_*.c.
//! Offsets are relative to the MDSS window at 0x9800000.
/// Distance between DMA pipes.
pub const PIPE: usize = 0x9000;
/// Distance between mixers and between ping-pong buffers.
pub const MIXER: usize = 0x8000;
/// Distance between blend stages.
pub const STAGE: usize = 0x30;
/// Distance between the two encoders of a DSC pair.
pub const ENCODER: usize = 0x100;
/// Distance between their wrappers.
pub const WRAPPER: usize = 0x80;
hw::regs! {
    /// CTL0, DMA0 to DMA5, LM0, LM1, PP0, PP1, DSC0, DSC1 and INTF1.
    pub map SDE {
        /// Core revision.
        MDSS_HW_VERSION: u32 = 0x00000, unordered;
        /// Decoder generation.
        UBWC_DEC_HW_VERSION: u32 = 0x00058, unordered;
        /// Global memory layout.
        UBWC_STATIC: u32 = 0x00144, unordered;
        /// Decoder compatibility version.
        UBWC_CTRL_2: u32 = 0x00150, unordered;
        /// Decoder prediction.
        UBWC_PREDICTION_MODE: u32 = 0x00154, unordered;
        /// Control path completion enable.
        INTR2_EN: u32 = 0x01008, unordered;
        /// Control path completion status.
        INTR2_STATUS: u32 = 0x0100c, unordered;
        /// Interface interrupt enable.
        INTR_EN: u32 = 0x01010, unordered;
        /// Interface interrupt status.
        INTR_STATUS: u32 = 0x01014, unordered;
        /// Interface interrupt clear.
        INTR_CLEAR: u32 = 0x01018, unordered;
        /// Control path completion clear.
        INTR2_CLEAR: u32 = 0x0102c, unordered;
        /// Interface mode.
        CTL_TOP: u32 = 0x20014, unordered;
        /// Publish shadow banks.
        CTL_FLUSH: u32 = 0x20018, unordered;
        /// Trigger command transfer.
        CTL_START: u32 = 0x2001c, unordered;
        /// Reset request.
        CTL_SW_RESET: u32 = 0x20030, unordered;
        /// Arm shadow configuration.
        CTL_PREPARE: u32 = 0x200d0, unordered;
        /// Active pixel mergers.
        CTL_MERGE_3D_ACTIVE: u32 = 0x200e4, unordered;
        /// Active compressors.
        CTL_DSC_ACTIVE: u32 = 0x200e8, unordered;
        /// Active writeback.
        CTL_WB_ACTIVE: u32 = 0x200ec, unordered;
        /// Active concurrent writeback.
        CTL_CWB_ACTIVE: u32 = 0x200f0, unordered;
        /// Active interfaces.
        CTL_INTF_ACTIVE: u32 = 0x200f4, unordered;
        /// Active chroma downsampler.
        CTL_CDM_ACTIVE: u32 = 0x200f8, unordered;
        /// Pipes that fetch.
        CTL_FETCH_PIPE_ACTIVE: u32 = 0x200fc, unordered;
        /// Compressor update mask.
        CTL_DSC_FLUSH: u32 = 0x20104, unordered;
        /// Interface update mask.
        CTL_INTF_FLUSH: u32 = 0x20110, unordered;
        /// Pipes that reach a mixer.
        CTL_PIPE_ACTIVE: u32 = 0x2012c, unordered;
        /// Mixers of this path.
        CTL_LAYER_ACTIVE: u32 = 0x20130, unordered;
        /// Master interface.
        CTL_INTF_MASTER: u32 = 0x20134, unordered;
        /// Force-on gate of a pipe.
        SSPP_CLK_CTRL: u32 = 0x98000, array(6, 0x9000), unordered;
        /// Rectangle multiplexing.
        SSPP_MULTI_REC_OP_MODE: u32 = 0x98010, array(6, 0x9000), unordered;
        /// Danger and safe enable.
        SSPP_QOS_CTRL: u32 = 0x98028, array(6, 0x9000), unordered;
        /// Underrun threshold.
        SSPP_DANGER_LUT: u32 = 0x9802c, array(6, 0x9000), unordered;
        /// Safe threshold.
        SSPP_SAFE_LUT: u32 = 0x98030, array(6, 0x9000), unordered;
        /// Request priority low.
        SSPP_CREQ_LUT_0: u32 = 0x98034, array(6, 0x9000), unordered;
        /// Request priority high.
        SSPP_CREQ_LUT_1: u32 = 0x98038, array(6, 0x9000), unordered;
        /// Pixel format.
        SSPP_SRC_FORMAT: u32 = 0x99000, array(6, 0x9000), unordered;
        /// Component order.
        SSPP_SRC_UNPACK_PATTERN: u32 = 0x99004, array(6, 0x9000), unordered;
        /// Reflection and compression.
        SSPP_SRC_OP_MODE: u32 = 0x99008, array(6, 0x9000), unordered;
        /// Crop dimensions.
        SSPP_SRC_SIZE: u32 = 0x99014, array(6, 0x9000), unordered;
        /// Crop origin.
        SSPP_SRC_XY: u32 = 0x99018, array(6, 0x9000), unordered;
        /// Destination dimensions.
        SSPP_OUT_SIZE: u32 = 0x9901c, array(6, 0x9000), unordered;
        /// Destination origin.
        SSPP_OUT_XY: u32 = 0x99020, array(6, 0x9000), unordered;
        /// First component horizontal extensions.
        SSPP_SW_PIX_EXT_LR: u32 = 0x99024, array(6, 0x9000), unordered;
        /// First component vertical extensions.
        SSPP_SW_PIX_EXT_TB: u32 = 0x99028, array(6, 0x9000), unordered;
        /// Other components horizontal extensions.
        SSPP_SW_PIX_EXT_LR_ODX: u32 = 0x99040, array(6, 0x9000), unordered;
        /// Other components vertical extensions.
        SSPP_SW_PIX_EXT_TB_ODX: u32 = 0x99044, array(6, 0x9000), unordered;
        /// First plane address.
        SSPP_SRC0_ADDR: u32 = 0x9904c, array(6, 0x9000), unordered;
        /// Second plane address.
        SSPP_SRC1_ADDR: u32 = 0x99050, array(6, 0x9000), unordered;
        /// Third plane or metadata.
        SSPP_SRC2_ADDR: u32 = 0x99054, array(6, 0x9000), unordered;
        /// Fourth plane or metadata.
        SSPP_SRC3_ADDR: u32 = 0x99058, array(6, 0x9000), unordered;
        /// Pitches of planes zero and two.
        SSPP_SRC_YSTRIDE0: u32 = 0x9905c, array(6, 0x9000), unordered;
        /// Pitches of planes one and three.
        SSPP_SRC_YSTRIDE1: u32 = 0x99060, array(6, 0x9000), unordered;
        /// Address protection per plane.
        SSPP_SRC_ADDR_SW_STATUS: u32 = 0x99074, array(6, 0x9000), unordered;
        /// Prefetch options.
        SSPP_CDP_CNTL: u32 = 0x99078, array(6, 0x9000), unordered;
        /// Decoder options.
        SSPP_UBWC_STATIC_CTRL: u32 = 0x99090, array(6, 0x9000), unordered;
        /// Decimation, in the register named after the statistics window.
        SSPP_UBWC_STATS_ROI: u32 = 0x99098, array(6, 0x9000), unordered;
        /// Exclusion rectangle enable.
        SSPP_EXCL_REC_CTRL: u32 = 0x990b4, array(6, 0x9000), unordered;
        /// Panel stacking.
        SSPP_LINE_INSERTION_CTRL: u32 = 0x990c0, array(6, 0x9000), unordered;
        /// Panel stacking height.
        SSPP_LINE_INSERTION_OUT_SIZE: u32 = 0x990c4, array(6, 0x9000), unordered;
        /// Decoder status and clear.
        SSPP_UBWC_ERROR_STATUS: u32 = 0x990d0, array(6, 0x9000), unordered;
        /// Mixer side of a split display.
        LM_OP_MODE: u32 = 0x0010_4000, array(2, 0x8000), unordered;
        /// Mixer dimensions.
        LM_OUT_SIZE: u32 = 0x0010_4004, array(2, 0x8000), unordered;
        /// Base stage source.
        LM_BG_SRC_SEL: u32 = 0x0010_4014, array(2, 0x8000), unordered;
        /// Border components zero and one.
        LM_BORDER_COLOR_0: u32 = 0x0010_401c, array(2, 0x8000), unordered;
        /// Border components two and three.
        LM_BORDER_COLOR_1: u32 = 0x0010_4020, array(2, 0x8000), unordered;
        /// Blending factors of the left mixer.
        LM_BLEND0_OP: u32 = 0x0010_4040, array(11, 0x30), unordered;
        /// Stage source of the left mixer.
        LM_BLEND0_FG_SRC_SEL: u32 = 0x0010_4044, array(11, 0x30), unordered;
        /// Foreground and background alpha of the left mixer.
        LM_BLEND0_CONST_ALPHA: u32 = 0x0010_4048, array(11, 0x30), unordered;
        /// Solid components zero and one of the left mixer.
        LM_FG_COLOR_FILL_COLOR_0: u32 = 0x0010_404c, array(11, 0x30), unordered;
        /// Solid components two and three of the left mixer.
        LM_FG_COLOR_FILL_COLOR_1: u32 = 0x0010_4050, array(11, 0x30), unordered;
        /// Solid dimensions of the left mixer.
        LM_FG_COLOR_FILL_SIZE: u32 = 0x0010_4054, array(11, 0x30), unordered;
        /// Solid origin of the left mixer.
        LM_FG_COLOR_FILL_XY: u32 = 0x0010_4058, array(11, 0x30), unordered;
        /// Overlap with the other ping-pong buffer.
        PPB_SIZE_OVERLAP: u32 = 0x0010_9018, array(2, 0x8000), unordered;
        /// Latency buffer in units of four pixels.
        PPB_FIFO_SIZE_CFG: u32 = 0x0010_901c, array(2, 0x8000), unordered;
        /// Output dither enable.
        PP_DITHER: u32 = 0x0010_90c0, array(2, 0x8000), unordered;
        /// Blending factors of the right mixer.
        LM1_BLEND0_OP: u32 = 0x0010_c040, array(11, 0x30), unordered;
        /// Stage source of the right mixer.
        LM1_BLEND0_FG_SRC_SEL: u32 = 0x0010_c044, array(11, 0x30), unordered;
        /// Foreground and background alpha of the right mixer.
        LM1_BLEND0_CONST_ALPHA: u32 = 0x0010_c048, array(11, 0x30), unordered;
        /// Solid components zero and one of the right mixer.
        LM1_FG_COLOR_FILL_COLOR_0: u32 = 0x0010_c04c, array(11, 0x30), unordered;
        /// Solid components two and three of the right mixer.
        LM1_FG_COLOR_FILL_COLOR_1: u32 = 0x0010_c050, array(11, 0x30), unordered;
        /// Solid dimensions of the right mixer.
        LM1_FG_COLOR_FILL_SIZE: u32 = 0x0010_c054, array(11, 0x30), unordered;
        /// Solid origin of the right mixer.
        LM1_FG_COLOR_FILL_XY: u32 = 0x0010_c058, array(11, 0x30), unordered;
        /// Coupling of the two encoders.
        DSC_CMN_MAIN_CNF: u32 = 0x0018_2000, unordered;
        /// Encoder output buffer.
        ENC_DF_CTRL: u32 = 0x0018_2100, array(2, 0x100), unordered;
        /// Stream syntax.
        DSC_MAIN_CONF: u32 = 0x0018_2130, array(2, 0x100), unordered;
        /// Picture dimensions.
        DSC_PICTURE_SIZE: u32 = 0x0018_2134, array(2, 0x100), unordered;
        /// Slice dimensions.
        DSC_SLICE_SIZE: u32 = 0x0018_2138, array(2, 0x100), unordered;
        /// Chunk length.
        DSC_MISC_SIZE: u32 = 0x0018_213c, array(2, 0x100), unordered;
        /// Transmit and decoder delay.
        DSC_HRD_DELAYS: u32 = 0x0018_2140, array(2, 0x100), unordered;
        /// Initial scale.
        DSC_RC_SCALE: u32 = 0x0018_2144, array(2, 0x100), unordered;
        /// Scale intervals.
        DSC_RC_SCALE_INC_DEC: u32 = 0x0018_2148, array(2, 0x100), unordered;
        /// First and second line budgets.
        DSC_RC_OFFSETS_1: u32 = 0x0018_214c, array(2, 0x100), unordered;
        /// Later lines and slice budgets.
        DSC_RC_OFFSETS_2: u32 = 0x0018_2150, array(2, 0x100), unordered;
        /// Initial and final offsets.
        DSC_RC_OFFSETS_3: u32 = 0x0018_2154, array(2, 0x100), unordered;
        /// Offsets of the second line in 4:2:0.
        DSC_RC_OFFSETS_4: u32 = 0x0018_2158, array(2, 0x100), unordered;
        /// Flatness detection.
        DSC_FLATNESS_QP: u32 = 0x0018_215c, array(2, 0x100), unordered;
        /// Rate buffer model.
        DSC_RC_MODEL_SIZE: u32 = 0x0018_2160, array(2, 0x100), unordered;
        /// Quantizer limits.
        DSC_RC_CONFIG: u32 = 0x0018_2164, array(2, 0x100), unordered;
        /// Buffer thresholds of encoder zero, four in a word.
        DSC_RC_BUF_THRESH: u32 = 0x0018_2168, array(4, 4), unordered;
        /// Minimum quantizers of encoder zero, five in a word.
        DSC_RC_MIN_QP: u32 = 0x0018_2178, array(3, 4), unordered;
        /// Maximum quantizers of encoder zero.
        DSC_RC_MAX_QP: u32 = 0x0018_2184, array(3, 4), unordered;
        /// Range offsets of encoder zero.
        DSC_RC_RANGE_BPG_OFFSETS: u32 = 0x0018_2190, array(3, 4), unordered;
        /// Buffer thresholds of encoder one.
        DSC1_RC_BUF_THRESH: u32 = 0x0018_2268, array(4, 4), unordered;
        /// Minimum quantizers of encoder one.
        DSC1_RC_MIN_QP: u32 = 0x0018_2278, array(3, 4), unordered;
        /// Maximum quantizers of encoder one.
        DSC1_RC_MAX_QP: u32 = 0x0018_2284, array(3, 4), unordered;
        /// Range offsets of encoder one.
        DSC1_RC_RANGE_BPG_OFFSETS: u32 = 0x0018_2290, array(3, 4), unordered;
        /// Ping-pong input of an encoder.
        DSC_CTL: u32 = 0x0018_2f00, array(2, 0x80), unordered;
        /// Encoder enable and input format.
        DSC_CFG: u32 = 0x0018_2f04, array(2, 0x80), unordered;
        /// Merge of four streams.
        DSC_4HS_MERGE_EN: u32 = 0x0018_2f10, array(2, 0x80), unordered;
        /// Merge padding.
        DSC_4HS_MERGE_CFG: u32 = 0x0018_2f14, array(2, 0x80), unordered;
        /// Compressed and wide output.
        INTF_CONFIG2: u32 = 0x0018_f060, unordered;
        /// Frame counter.
        INTF_FRAME_COUNT: u32 = 0x0018_f0ac, unordered;
        /// Line counter and reset.
        INTF_LINE_COUNT: u32 = 0x0018_f0b0, unordered;
        /// Ping-pong input.
        INTF_MUX: u32 = 0x0018_f25c, unordered;
        /// Underflow counter.
        INTF_UNDERRUN_COUNT: u32 = 0x0018_f268, unordered;
        /// Tear signal input.
        INTF_TEAR_MDP_VSYNC_SEL: u32 = 0x0018_f280, unordered;
        /// Tear checker.
        INTF_TEAR_TEAR_CHECK_EN: u32 = 0x0018_f284, unordered;
        /// Reference divisor and tear input enable.
        INTF_TEAR_SYNC_CONFIG_VSYNC: u32 = 0x0018_f288, unordered;
        /// Wrap of the internal line counter.
        INTF_TEAR_SYNC_CONFIG_HEIGHT: u32 = 0x0018_f28c, unordered;
        /// Write counter.
        INTF_TEAR_SYNC_WRCOUNT: u32 = 0x0018_f290, unordered;
        /// Line counter value at a tear pulse.
        INTF_TEAR_VSYNC_INIT_VAL: u32 = 0x0018_f294, unordered;
        /// Panel read line.
        INTF_TEAR_INT_COUNT_VAL: u32 = 0x0018_f298, unordered;
        /// Start and continue thresholds.
        INTF_TEAR_SYNC_THRESH: u32 = 0x0018_f29c, unordered;
        /// First line of the start window.
        INTF_TEAR_START_POS: u32 = 0x0018_f2a0, unordered;
        /// Read pointer event line.
        INTF_TEAR_RD_PTR_IRQ: u32 = 0x0018_f2a4, unordered;
        /// Write pointer event line.
        INTF_TEAR_WR_PTR_IRQ: u32 = 0x0018_f2a8, unordered;
        /// Lines written to the panel.
        INTF_TEAR_LINE_COUNT: u32 = 0x0018_f2b0, unordered;
        /// Repeat the frame.
        INTF_TEAR_AUTOREFRESH_CONFIG: u32 = 0x0018_f2b4, unordered;
        /// Tear detection line.
        INTF_TEAR_TEAR_DETECT_CTRL: u32 = 0x0018_f2b8, unordered;
        /// Upper halves of the thresholds.
        INTF_TEAR_SYNC_THRESH_EXT: u32 = 0x0018_f2e0, unordered;
        /// Upper half of the write counter.
        INTF_TEAR_SYNC_WRCOUNT_EXT: u32 = 0x0018_f2e4, unordered;
        /// Tear interrupt enable.
        TEAR_INTR_EN: u32 = 0x0018_f800, unordered;
        /// Tear interrupt status.
        TEAR_INTR_STATUS: u32 = 0x0018_f804, unordered;
        /// Tear interrupt clear.
        TEAR_INTR_CLEAR: u32 = 0x0018_f808, unordered;
    }
}
hw::regs! {
    /// Bus interface window at 0x9b16000.
    pub map VBIF {
        /// Outstanding reads, four clients in a word.
        VBIF_IN_RD_LIM_CONF0: u32 = 0x00b0, array(4, 4), unordered;
        /// Memory type, eight clients in a word.
        VBIF_OUT_AXI_AMEMTYPE_CONF0: u32 = 0x0160, array(2, 4), unordered;
        /// Outer shareable clients.
        VBIF_OUT_AXI_ASHARED: u32 = 0x0170, unordered;
        /// Inner shareable clients.
        VBIF_OUT_AXI_AINNERSHARED: u32 = 0x0174, unordered;
        /// Pending errors.
        VBIF_XIN_PND_ERR: u32 = 0x0190, unordered;
        /// Source errors.
        VBIF_XIN_SRC_ERR: u32 = 0x0194, unordered;
        /// Error clear.
        VBIF_XIN_CLR_ERR: u32 = 0x019c, unordered;
        /// Halt request.
        VBIF_XIN_HALT_CTRL0: u32 = 0x0200, unordered;
        /// Halt acknowledgement in the upper half.
        VBIF_XIN_HALT_CTRL1: u32 = 0x0204, unordered;
        /// Priority per level, eight clients in a word.
        VBIF_XINL_QOS_RP_REMAP: u32 = 0x0550, array(16, 4), unordered;
        /// Level per level, eight clients in a word.
        VBIF_XINL_QOS_LVL_REMAP: u32 = 0x0590, array(16, 4), unordered;
    }
}
