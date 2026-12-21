//! SDE 6.6 block layout from holi-sde-common.dtsi and sde_hw_*.c.
hw::regs! {
    /// MDSS registers. SSPP indices zero and one select VIG0 and DMA0.
    pub map SDE {
        /// Core revision.
        MDSS_HW_VERSION: u32 = 0x00000, unordered;
        /// Read-only summary of the MDSS interrupt sources.
        HW_INTR_STATUS: u32 = 0x00010, unordered;
        /// Global memory layout.
        UBWC_STATIC: u32 = 0x00144, unordered;
        /// Main interrupt enable.
        INTR_EN: u32 = 0x01010, unordered;
        /// Main interrupt status.
        INTR_STATUS: u32 = 0x01014, unordered;
        /// Main interrupt clear.
        INTR_CLEAR: u32 = 0x01018, unordered;
        /// Histogram interrupt enable.
        HIST_INTR_EN: u32 = 0x0101c, unordered;
        /// Histogram interrupt status.
        HIST_INTR_STATUS: u32 = 0x01020, unordered;
        /// Histogram interrupt acknowledgement.
        HIST_INTR_CLEAR: u32 = 0x01024, unordered;
        /// VIG and DMA force-on gates.
        MDP_CLK_CTRL: u32 = 0x012ac, unordered;
        /// Shared inverse gamma ports C0 through C2.
        IGC_C0: u32 = 0x01300, array(3, 4), unordered;
        /// Primary source routing.
        CTL_LAYER: u32 = 0x02000, unordered;
        /// Interface mode.
        CTL_TOP: u32 = 0x02014, unordered;
        /// Publish shadow banks.
        CTL_FLUSH: u32 = 0x02018, unordered;
        /// Trigger command transfer.
        CTL_START: u32 = 0x0201c, unordered;
        /// Reset request.
        CTL_SW_RESET: u32 = 0x02030, unordered;
        /// Extended source routing.
        CTL_LAYER_EXT: u32 = 0x02040, unordered;
        /// DMA second rectangle routing.
        CTL_LAYER_EXT2: u32 = 0x02070, unordered;
        /// VIG second rectangle routing.
        CTL_LAYER_EXT3: u32 = 0x020a0, unordered;
        /// Arm shadow configuration.
        CTL_PREPARE: u32 = 0x020d0, unordered;
        /// Active compressors.
        CTL_DSC_ACTIVE: u32 = 0x020e8, unordered;
        /// Active interfaces.
        CTL_INTF_ACTIVE: u32 = 0x020f4, unordered;
        /// Active source pipes.
        CTL_FETCH_PIPE_ACTIVE: u32 = 0x020fc, unordered;
        /// Compressor update mask.
        CTL_DSC_FLUSH: u32 = 0x02104, unordered;
        /// Interface update mask.
        CTL_INTF_FLUSH: u32 = 0x02110, unordered;
        /// Master interface.
        CTL_INTF_MASTER: u32 = 0x02134, unordered;
        /// Post-processing update mask.
        CTL_DSPP_0_FLUSH: u32 = 0x0213c, unordered;
        /// Crop dimensions.
        SSPP_SRC_SIZE: u32 = 0x05000, array(2, 0x20000), unordered;
        /// Crop origin.
        SSPP_SRC_XY: u32 = 0x05008, array(2, 0x20000), unordered;
        /// Destination dimensions.
        SSPP_OUT_SIZE: u32 = 0x0500c, array(2, 0x20000), unordered;
        /// Destination origin.
        SSPP_OUT_XY: u32 = 0x05010, array(2, 0x20000), unordered;
        /// First component address.
        SSPP_SRC0_ADDR: u32 = 0x05014, array(2, 0x20000), unordered;
        /// Second component address.
        SSPP_SRC1_ADDR: u32 = 0x05018, array(2, 0x20000), unordered;
        /// Third component or metadata.
        SSPP_SRC2_ADDR: u32 = 0x0501c, array(2, 0x20000), unordered;
        /// Fourth component or metadata.
        SSPP_SRC3_ADDR: u32 = 0x05020, array(2, 0x20000), unordered;
        /// Pitches for components zero and one.
        SSPP_SRC_YSTRIDE0: u32 = 0x05024, array(2, 0x20000), unordered;
        /// Pitches for components two and three.
        SSPP_SRC_YSTRIDE1: u32 = 0x05028, array(2, 0x20000), unordered;
        /// Pixel format.
        SSPP_SRC_FORMAT: u32 = 0x05030, array(2, 0x20000), unordered;
        /// Component order.
        SSPP_SRC_UNPACK_PATTERN: u32 = 0x05034, array(2, 0x20000), unordered;
        /// Reflection and compression.
        SSPP_SRC_OP_MODE: u32 = 0x05038, array(2, 0x20000), unordered;
        /// Occlusion enables.
        SSPP_EXCL_REC_CTL: u32 = 0x05040, array(2, 0x20000), unordered;
        /// Memory channel swizzle.
        SSPP_UBWC_STATIC_CTRL: u32 = 0x05044, array(2, 0x20000), unordered;
        /// Tile bank selection.
        SSPP_FETCH_CONFIG: u32 = 0x05048, array(2, 0x20000), unordered;
        /// Underrun threshold.
        SSPP_DANGER_LUT: u32 = 0x05060, array(2, 0x20000), unordered;
        /// Safe threshold.
        SSPP_SAFE_LUT: u32 = 0x05064, array(2, 0x20000), unordered;
        /// Danger and safe enable.
        SSPP_QOS_CTRL: u32 = 0x0506c, array(2, 0x20000), unordered;
        /// Address protection per plane, including multirect pairs.
        SSPP_SRC_ADDR_SW_STATUS: u32 = 0x05070, array(2,0x20000), unordered;
        /// Request priority low.
        SSPP_CREQ_LUT_0: u32 = 0x05074, array(2, 0x20000), unordered;
        /// Request priority high.
        SSPP_CREQ_LUT_1: u32 = 0x05078, array(2, 0x20000), unordered;
        /// Horizontal and vertical decimation.
        SSPP_DECIMATION_CONFIG: u32 = 0x050b4, unordered;
        /// Luma horizontal extensions.
        SSPP_SW_PIX_EXT_C0_LR: u32 = 0x05100, array(2, 0x20000), unordered;
        /// Luma vertical extensions.
        SSPP_SW_PIX_EXT_C0_TB: u32 = 0x05104, array(2, 0x20000), unordered;
        /// Luma fetch dimensions.
        SSPP_SW_PIX_EXT_C0_REQ_PIXELS: u32 = 0x05108, array(2, 0x20000), unordered;
        /// Chroma horizontal extensions.
        SSPP_SW_PIX_EXT_C1C2_LR: u32 = 0x05110, array(2, 0x20000), unordered;
        /// Chroma vertical extensions.
        SSPP_SW_PIX_EXT_C1C2_TB: u32 = 0x05114, array(2, 0x20000), unordered;
        /// Chroma fetch dimensions.
        SSPP_SW_PIX_EXT_C1C2_REQ_PIXELS: u32 = 0x05118, array(2, 0x20000), unordered;
        /// Alpha horizontal extensions.
        SSPP_SW_PIX_EXT_C3_LR: u32 = 0x05120, array(2, 0x20000), unordered;
        /// Alpha vertical extensions.
        SSPP_SW_PIX_EXT_C3_TB: u32 = 0x05124, array(2, 0x20000), unordered;
        /// Alpha fetch dimensions.
        SSPP_SW_PIX_EXT_C3_REQ_PIXELS: u32 = 0x05128, array(2, 0x20000), unordered;
        /// Prefetch options.
        SSPP_CDP_CNTL: u32 = 0x05134, array(2, 0x20000), unordered;
        /// Decoder status and clear.
        SSPP_UBWC_ERROR_STATUS: u32 = 0x05138, array(2, 0x20000), unordered;
        /// Second prefetch options.
        SSPP_CDP_CNTL_REC1: u32 = 0x0513c, array(2, 0x20000), unordered;
        /// Second destination dimensions.
        SSPP_OUT_SIZE_REC1: u32 = 0x05160, array(2, 0x20000), unordered;
        /// Second destination origin.
        SSPP_OUT_XY_REC1: u32 = 0x05164, array(2, 0x20000), unordered;
        /// Second crop origin.
        SSPP_SRC_XY_REC1: u32 = 0x05168, array(2, 0x20000), unordered;
        /// Second crop dimensions.
        SSPP_SRC_SIZE_REC1: u32 = 0x0516c, array(2, 0x20000), unordered;
        /// Rectangle multiplexing.
        SSPP_MULTIRECT_OPMODE: u32 = 0x05170, array(2, 0x20000), unordered;
        /// Second pixel format.
        SSPP_SRC_FORMAT_REC1: u32 = 0x05174, array(2, 0x20000), unordered;
        /// Second component order.
        SSPP_SRC_UNPACK_PATTERN_REC1: u32 = 0x05178, array(2, 0x20000), unordered;
        /// Second reflection and compression.
        SSPP_SRC_OP_MODE_REC1: u32 = 0x0517c, array(2, 0x20000), unordered;
        /// Second occlusion dimensions.
        SSPP_EXCL_REC_SIZE_REC1: u32 = 0x05184, array(2, 0x20000), unordered;
        /// Second occlusion origin.
        SSPP_EXCL_REC_XY_REC1: u32 = 0x05188, array(2, 0x20000), unordered;
        /// Occlusion dimensions.
        SSPP_EXCL_REC_SIZE: u32 = 0x051b4, array(2, 0x20000), unordered;
        /// Occlusion origin.
        SSPP_EXCL_REC_XY: u32 = 0x051b8, array(2, 0x20000), unordered;
        /// Scaling mode.
        QSEED3_OP_MODE: u32 = 0x05a04, unordered;
        /// Luma and chroma phase deltas.
        QSEED3_PHASE_STEP_Y_H: u32 = 0x05a10, array(4, 4), unordered;
        /// Horizontal and vertical preload.
        QSEED3_PRELOAD: u32 = 0x05a20, unordered;
        /// Luma or RGB dimensions.
        QSEED3_SRC_SIZE_Y_RGB_A: u32 = 0x05a40, unordered;
        /// Chroma dimensions.
        QSEED3_SRC_SIZE_UV: u32 = 0x05a44, unordered;
        /// Scaler output.
        QSEED3_DST_SIZE: u32 = 0x05a48, unordered;
        /// Luma and chroma initial phases.
        QSEED3_PHASE_INIT_Y_H: u32 = 0x05a90, array(4, 4), unordered;
        /// YUV to RGB mode.
        SSPP_VIG_CSC_10_OP_MODE: u32 = 0x06a00, unordered;
        /// Signed Q3.9 matrix.
        CSC_MATRIX: u32 = 0x06a04, array(5, 4), unordered;
        /// Input clamps.
        CSC_PRE_CLAMP: u32 = 0x06a18, array(3, 4), unordered;
        /// Output clamps.
        CSC_POST_CLAMP: u32 = 0x06a24, array(3, 4), unordered;
        /// Input offsets.
        CSC_PRE_BIAS: u32 = 0x06a30, array(3, 4), unordered;
        /// Output offsets.
        CSC_POST_BIAS: u32 = 0x06a3c, array(3, 4), unordered;
        /// Alpha out.
        LM_OP_MODE: u32 = 0x45000, unordered;
        /// Mixer dimensions.
        LM_OUT_SIZE: u32 = 0x45004, unordered;
        /// Border components zero and one.
        LM_BORDER_COLOR_0: u32 = 0x45008, unordered;
        /// Border components two and three.
        LM_BORDER_COLOR_1: u32 = 0x45010, unordered;
        /// Stage blending factors.
        LM_BLEND0_OP: u32 = 0x45020, array(4, 0x18), unordered;
        /// Foreground and background alpha.
        LM_BLEND0_CONST_ALPHA: u32 = 0x45024, array(4, 0x18), unordered;
        /// Solid fill components zero and one.
        LM_FG_COLOR_FILL_COLOR_0: u32 = 0x45028, array(4, 0x18), unordered;
        /// Solid fill components two and three.
        LM_FG_COLOR_FILL_COLOR_1: u32 = 0x4502c, array(4, 0x18), unordered;
        /// Fill dimensions.
        LM_FG_COLOR_FILL_SIZE: u32 = 0x45030, array(4, 0x18), unordered;
        /// Fill origin.
        LM_FG_COLOR_FILL_XY: u32 = 0x45034, array(4, 0x18), unordered;
        /// Signature configuration.
        LM_MISR_CTRL: u32 = 0x45310, unordered;
        /// Signature result.
        LM_MISR_SIGNATURE: u32 = 0x45314, unordered;
        /// DSPP0 inverse gamma enable.
        IGC_OPMODE: u32 = 0x55000, unordered;
        /// Inverse gamma dither strength.
        IGC_DITHER: u32 = 0x557e0, unordered;
        /// Picture adjustment enables.
        PA_OPMODE: u32 = 0x55800, unordered;
        /// Freeze V histogram counters.
        PA_HIST_CTRL: u32 = 0x55804, unordered;
        /// Publish the inactive value table.
        PA_LUTV_SWAP: u32 = 0x55818, unordered;
        /// Hue offset.
        PA_HUE: u32 = 0x5581c, unordered;
        /// Saturation adjustment.
        PA_SAT: u32 = 0x55820, unordered;
        /// Value adjustment.
        PA_VAL: u32 = 0x55824, unordered;
        /// Contrast adjustment.
        PA_CONT: u32 = 0x55828, unordered;
        /// Picture dither strength and mode.
        PA_DITH: u32 = 0x5582c, unordered;
        /// Picture dither matrix.
        PA_DITH_MATRIX: u32 = 0x55830, array(4, 4), unordered;
        /// Memory color and six-zone hold controls.
        PA_PWL_HOLD: u32 = 0x55840, unordered;
        /// Value lookup enable.
        PA_LUTV_CTRL: u32 = 0x5584c, unordered;
        /// Memory color qualifiers and adjustments.
        MEMCOL_PWL0: u32 = 0x55880, array(15, 4), unordered;
        /// Memory color extended adjustment and gain.
        MEMCOL_PWL2: u32 = 0x558bc, array(6, 4), unordered;
        /// Six-zone index reset and hue data.
        SZ_ADJ_CURVE_P0: u32 = 0x55900, unordered;
        /// Six-zone saturation and value data.
        SZ_ADJ_CURVE_P1: u32 = 0x55904, unordered;
        /// Six-zone threshold and adjustment pair.
        SZ_THRESHOLDS: u32 = 0x55908, array(3, 4), unordered;
        /// Paired ten-bit value samples.
        PA_LUTV: u32 = 0x55a00, array(128, 4), unordered;
        /// V histogram bins.
        PA_HIST_DATA: u32 = 0x55c00, array(256, 4), unordered;
        /// Polynomial color correction enable.
        PCC_OP_MODE: u32 = 0x56700, unordered;
        /// Eleven RGB coefficient triples.
        PCC_COEFF: u32 = 0x56704, array(33, 4), unordered;
        /// Post-gamma enable and rounding.
        PGC_OP_MODE: u32 = 0x567c0, unordered;
        /// Gamma LUT data ports.
        PGC_C0: u32 = 0x567c4, array(3, 8), unordered;
        /// Gamma LUT index ports.
        PGC_C0_INDEX: u32 = 0x567c8, array(3, 8), unordered;
        /// Publish the inactive gamma table.
        PGC_LUT_SWAP: u32 = 0x567dc, unordered;
        /// Corner regions and column masks.
        SDE_HW_RC_REG1: u32 = 0x6a804, unordered;
        /// Top and bottom vertical bounds.
        SDE_HW_RC_REG2: u32 = 0x6a808, unordered;
        /// Column widths.
        SDE_HW_RC_REG3: u32 = 0x6a80c, array(2, 4), unordered;
        /// Top region segment addresses.
        SDE_HW_RC_REG5: u32 = 0x6a814, array(2, 4), unordered;
        /// Bottom region segment addresses.
        SDE_HW_RC_REG7: u32 = 0x6a81c, array(2, 4), unordered;
        /// Mixer merge mode.
        SDE_HW_RC_REG9: u32 = 0x6a824, unordered;
        /// Mask SRAM data port.
        SDE_HW_RC_REG10: u32 = 0x6a828, unordered;
        /// First ROI row.
        SDE_HW_RC_REG13: u32 = 0x6a834, unordered;
        /// Enable video.
        INTF_TIMING_ENGINE_EN: u32 = 0x6b800, unordered;
        /// Active-window and fetch enables.
        INTF_CONFIG: u32 = 0x6b804, unordered;
        /// Horizontal period and pulse.
        INTF_HSYNC_CTL: u32 = 0x6b808, unordered;
        /// Frame pixel clocks.
        INTF_VSYNC_PERIOD_F0: u32 = 0x6b80c, unordered;
        /// Vertical pulse pixel clocks.
        INTF_VSYNC_PULSE_WIDTH_F0: u32 = 0x6b814, unordered;
        /// First visible row.
        INTF_DISPLAY_V_START_F0: u32 = 0x6b81c, unordered;
        /// End of last visible row.
        INTF_DISPLAY_V_END_F0: u32 = 0x6b824, unordered;
        /// First active row.
        INTF_ACTIVE_V_START_F0: u32 = 0x6b82c, unordered;
        /// Last active row.
        INTF_ACTIVE_V_END_F0: u32 = 0x6b834, unordered;
        /// Horizontal display window.
        INTF_DISPLAY_HCTL: u32 = 0x6b83c, unordered;
        /// Horizontal active window.
        INTF_ACTIVE_HCTL: u32 = 0x6b840, unordered;
        /// Border color.
        INTF_BORDER_COLOR: u32 = 0x6b844, unordered;
        /// Underflow diagnostic color.
        INTF_UNDERFLOW_COLOR: u32 = 0x6b848, unordered;
        /// Horizontal offset.
        INTF_HSYNC_SKEW: u32 = 0x6b84c, unordered;
        /// Sync sense.
        INTF_POLARITY_CTL: u32 = 0x6b850, unordered;
        /// Data lane configuration.
        INTF_CONFIG2: u32 = 0x6b860, unordered;
        /// Horizontal data window.
        INTF_DISPLAY_DATA_HCTL: u32 = 0x6b864, unordered;
        /// Horizontal active data.
        INTF_ACTIVE_DATA_HCTL: u32 = 0x6b868, unordered;
        /// Output format.
        INTF_PANEL_FORMAT: u32 = 0x6b890, unordered;
        /// Counter enables.
        INTF_FRAME_LINE_COUNT_EN: u32 = 0x6b8a8, unordered;
        /// Current frame.
        INTF_FRAME_COUNT: u32 = 0x6b8ac, unordered;
        /// Current scanline.
        INTF_LINE_COUNT: u32 = 0x6b8b0, unordered;
        /// Prefetch trigger.
        INTF_PROG_FETCH_START: u32 = 0x6b970, unordered;
        /// Interface signature configuration.
        INTF_MISR_CTRL: u32 = 0x6b980, unordered;
        /// Interface signature result.
        INTF_MISR_SIGNATURE: u32 = 0x6b984, unordered;
        /// Select ping-pong input.
        INTF_MUX: u32 = 0x6ba5c, unordered;
        /// Underflow counter.
        INTF_UNDERRUN_COUNT: u32 = 0x6ba68, unordered;
        /// Timing engine state.
        INTF_STATUS: u32 = 0x6ba6c, unordered;
        /// Tear signal input.
        INTF_TEAR_MDP_VSYNC_SEL: u32 = 0x6ba80, unordered;
        /// Tear checker.
        INTF_TEAR_TEAR_CHECK_EN: u32 = 0x6ba84, unordered;
        /// Counter divisor and enables.
        INTF_TEAR_SYNC_CONFIG_VSYNC: u32 = 0x6ba88, unordered;
        /// Vertical counter modulus.
        INTF_TEAR_SYNC_CONFIG_HEIGHT: u32 = 0x6ba8c, unordered;
        /// Initial write count.
        INTF_TEAR_SYNC_WRCOUNT: u32 = 0x6ba90, unordered;
        /// Initial counter value.
        INTF_TEAR_VSYNC_INIT_VAL: u32 = 0x6ba94, unordered;
        /// Current virtual scanline.
        INTF_TEAR_INT_COUNT_VAL: u32 = 0x6ba98, unordered;
        /// Start and continue thresholds.
        INTF_TEAR_SYNC_THRESH: u32 = 0x6ba9c, unordered;
        /// Tear-check start.
        INTF_TEAR_START_POS: u32 = 0x6baa0, unordered;
        /// Read pointer event.
        INTF_TEAR_RD_PTR_IRQ: u32 = 0x6baa4, unordered;
        /// Write pointer event.
        INTF_TEAR_WR_PTR_IRQ: u32 = 0x6baa8, unordered;
        /// Write count.
        INTF_TEAR_LINE_COUNT: u32 = 0x6bab0, unordered;
        /// Auto-refresh enable and interval.
        INTF_TEAR_AUTOREFRESH_CONFIG: u32 = 0x6bab4, unordered;
        /// Tear interrupt enable.
        TEAR_INTR_EN: u32 = 0x6e800, unordered;
        /// Tear interrupt status.
        TEAR_INTR_STATUS: u32 = 0x6e804, unordered;
        /// Tear interrupt clear.
        TEAR_INTR_CLEAR: u32 = 0x6e808, unordered;
        /// Compression.
        PP_DSC_MODE: u32 = 0x710a0, unordered;
        /// Output word order.
        PP_DCE_DATA_OUT_SWAP: u32 = 0x710c8, unordered;
        /// Dither enable.
        PP_DITHER: u32 = 0x740e0, unordered;
        /// Target component widths.
        PP_DITHER_DEPTH: u32 = 0x740e4, unordered;
        /// Threshold matrix.
        PP_DITHER_MATRIX: u32 = 0x740e8, array(4, 4), unordered;
        /// Compression mode.
        DSC_COMMON_MODE: u32 = 0x81000, unordered;
        /// Buffering and sample characteristics.
        DSC_ENC: u32 = 0x81004, unordered;
        /// Frame geometry.
        DSC_PICTURE: u32 = 0x81008, unordered;
        /// Slice geometry.
        DSC_SLICE: u32 = 0x8100c, unordered;
        /// Compressed line bytes.
        DSC_CHUNK_SIZE: u32 = 0x81010, unordered;
        /// Transmitter and receiver delay.
        DSC_DELAY: u32 = 0x81014, unordered;
        /// Initial scale.
        DSC_SCALE_INITIAL: u32 = 0x81018, unordered;
        /// Decrement interval.
        DSC_SCALE_DEC_INTERVAL: u32 = 0x8101c, unordered;
        /// Increment interval.
        DSC_SCALE_INC_INTERVAL: u32 = 0x81020, unordered;
        /// First line offset.
        DSC_FIRST_LINE_BPG_OFFSET: u32 = 0x81024, unordered;
        /// Non-first line and slice offsets.
        DSC_BPG_OFFSET: u32 = 0x81028, unordered;
        /// Initial and final offsets.
        DSC_DSC_OFFSET: u32 = 0x8102c, unordered;
        /// Flatness detection.
        DSC_FLATNESS: u32 = 0x81030, unordered;
        /// Buffer model size.
        DSC_RC_MODEL_SIZE: u32 = 0x81034, unordered;
        /// Target, increment limits and edge factor.
        DSC_RC: u32 = 0x81038, unordered;
        /// Buffer thresholds.
        DSC_RC_BUF_THRESH: u32 = 0x8103c, array(14, 4), unordered;
        /// Minimum quantization.
        DSC_RANGE_MIN_QP: u32 = 0x81074, array(15, 4), unordered;
        /// Maximum quantization.
        DSC_RANGE_MAX_QP: u32 = 0x810b0, array(15, 4), unordered;
        /// Range offsets.
        DSC_RANGE_BPG_OFFSET: u32 = 0x810ec, array(15, 4), unordered;
        /// Ping-pong input select.
        DSC_CTL: u32 = 0x82800, unordered;
    }
}
hw::regs! {
    /// Separate video bus interface aperture.
    pub map VBIF {
        /// Memory attributes.
        VBIF_OUT_AXI_AMEMTYPE_CONF0: u32 = 0x00160, unordered;
        /// Outer shareable requests.
        VBIF_OUT_AXI_ASHARED: u32 = 0x00170, unordered;
        /// Inner shareable requests.
        VBIF_OUT_AXI_AINNERSHARED: u32 = 0x00174, unordered;
        /// Bus errors pending.
        VBIF_XIN_PND_ERR: u32 = 0x00190, unordered;
        /// Bus errors by source.
        VBIF_XIN_SRC_ERR: u32 = 0x00194, unordered;
        /// Clear client faults.
        VBIF_XIN_CLR_ERR: u32 = 0x0019c, unordered;
        /// Drain requests.
        VBIF_XIN_HALT_CTRL0: u32 = 0x00200, unordered;
        /// Drain status.
        VBIF_XIN_HALT_CTRL1: u32 = 0x00204, unordered;
        /// Priority levels.
        VBIF_XINL_QOS_RP_REMAP_000: u32 = 0x00550, array(8, 8), unordered;
        /// Quality of service levels.
        VBIF_XINL_QOS_LVL_REMAP_000: u32 = 0x00590, array(8, 8), unordered;
    }
}

hw::regs! {
    /// Separate SID aperture. linux: sde_hw_top.c.
    pub map SID {
        /// Rotator read stream.
        MDP_SID_ROT_RD:u32=0x20, unordered;
        /// Rotator write stream.
        MDP_SID_ROT_WR:u32=0x24, unordered;
    }
}
