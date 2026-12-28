//! SDE 13.0 block layout from canoe-sde-common.dtsi and sde_hw_*.c.
//! Offsets are relative to the MDSS window at 0x9800000.
/// Distance between source pipes. DMA0 is twelve of them above VIG0.
pub const PIPE: usize = 0x9000;
/// Distance between mixers and between ping-pong buffers.
pub const MIXER: usize = 0x8000;
/// Distance between blend stages.
pub const STAGE: usize = 0x30;
/// Distance between the two encoders of a DSC pair.
pub const ENCODER: usize = 0x100;
/// Distance between their wrappers.
pub const WRAPPER: usize = 0x80;
/// Distance between control paths.
pub const CTL: usize = 0x1000;
/// Distance between pairs of mixers.
pub const PAIR: usize = 2 * MIXER;
/// Distance between pixel mergers.
pub const MERGE: usize = 0x1000;
/// Distance between the protected halves of control paths.
pub const HYP: usize = 0x80;
hw::regs! {
    /// CTL0, VIG0 to VIG3, DMA0 to DMA5, LM0, LM1, PP0, PP1, DSC0, DSC1, INTF1, INTF0,
    /// the mergers and WB2. The other paths see their CTL, mixers and
    /// ping-pong buffers at the offsets of the first path.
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
        /// Vote clients a control path may use.
        HYP_CTL_CESTA_RESERVE: u32 = 0x03144, array(6, 0x80), unordered;
        /// Interface mode.
        CTL_TOP: u32 = 0x20014, unordered;
        /// Publish shadow banks.
        CTL_FLUSH: u32 = 0x20018;
        /// Trigger command transfer.
        CTL_START: u32 = 0x2001c;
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
        /// Merger update mask.
        CTL_MERGE_3D_FLUSH: u32 = 0x20100, unordered;
        /// Compressor update mask.
        CTL_DSC_FLUSH: u32 = 0x20104, unordered;
        /// Writeback update mask.
        CTL_WB_FLUSH: u32 = 0x20108, unordered;
        /// Interface update mask.
        CTL_INTF_FLUSH: u32 = 0x20110, unordered;
        /// Pipes that reach a mixer.
        CTL_PIPE_ACTIVE: u32 = 0x2012c, unordered;
        /// Mixers of this path.
        CTL_LAYER_ACTIVE: u32 = 0x20130, unordered;
        /// Master interface.
        CTL_INTF_MASTER: u32 = 0x20134, unordered;
        /// Hand a frame to a vote client.
        CTL_CESTA_FLUSH: u32 = 0x20300, array(9, 4), unordered;
        /// Vote clients that did not take their word yet.
        CTL_CESTA_FLUSH_COMPLETE: u32 = 0x20340, unordered;
        /// Video pipes: force-on gate of a pipe.
        VIG_CLK_CTRL: u32 = 0x2c000, array(4, 0x9000), unordered;
        /// Video pipes: rectangle multiplexing.
        VIG_MULTI_REC_OP_MODE: u32 = 0x2c010, array(4, 0x9000), unordered;
        /// Video pipes: danger and safe enable.
        VIG_QOS_CTRL: u32 = 0x2c028, array(4, 0x9000), unordered;
        /// Video pipes: underrun threshold.
        VIG_DANGER_LUT: u32 = 0x2c02c, array(4, 0x9000), unordered;
        /// Video pipes: safe threshold.
        VIG_SAFE_LUT: u32 = 0x2c030, array(4, 0x9000), unordered;
        /// Video pipes: request priority low.
        VIG_CREQ_LUT_0: u32 = 0x2c034, array(4, 0x9000), unordered;
        /// Video pipes: request priority high.
        VIG_CREQ_LUT_1: u32 = 0x2c038, array(4, 0x9000), unordered;
        /// Video pipes: pixel format.
        VIG_SRC_FORMAT: u32 = 0x2d000, array(4, 0x9000), unordered;
        /// Video pipes: component order.
        VIG_SRC_UNPACK_PATTERN: u32 = 0x2d004, array(4, 0x9000), unordered;
        /// Video pipes: reflection and compression.
        VIG_SRC_OP_MODE: u32 = 0x2d008, array(4, 0x9000), unordered;
        /// Video pipes: crop dimensions.
        VIG_SRC_SIZE: u32 = 0x2d014, array(4, 0x9000), unordered;
        /// Video pipes: crop origin.
        VIG_SRC_XY: u32 = 0x2d018, array(4, 0x9000), unordered;
        /// Video pipes: destination dimensions.
        VIG_OUT_SIZE: u32 = 0x2d01c, array(4, 0x9000), unordered;
        /// Video pipes: destination origin.
        VIG_OUT_XY: u32 = 0x2d020, array(4, 0x9000), unordered;
        /// Video pipes: first component horizontal extensions.
        VIG_SW_PIX_EXT_LR: u32 = 0x2d024, array(4, 0x9000), unordered;
        /// Video pipes: first component vertical extensions.
        VIG_SW_PIX_EXT_TB: u32 = 0x2d028, array(4, 0x9000), unordered;
        /// Video pipes: other components horizontal extensions.
        VIG_SW_PIX_EXT_LR_ODX: u32 = 0x2d040, array(4, 0x9000), unordered;
        /// Video pipes: other components vertical extensions.
        VIG_SW_PIX_EXT_TB_ODX: u32 = 0x2d044, array(4, 0x9000), unordered;
        /// Video pipes: first plane address.
        VIG_SRC0_ADDR: u32 = 0x2d04c, array(4, 0x9000), unordered;
        /// Video pipes: second plane address.
        VIG_SRC1_ADDR: u32 = 0x2d050, array(4, 0x9000), unordered;
        /// Video pipes: third plane or metadata.
        VIG_SRC2_ADDR: u32 = 0x2d054, array(4, 0x9000), unordered;
        /// Video pipes: fourth plane or metadata.
        VIG_SRC3_ADDR: u32 = 0x2d058, array(4, 0x9000), unordered;
        /// Video pipes: pitches of planes zero and two.
        VIG_SRC_YSTRIDE0: u32 = 0x2d05c, array(4, 0x9000), unordered;
        /// Video pipes: pitches of planes one and three.
        VIG_SRC_YSTRIDE1: u32 = 0x2d060, array(4, 0x9000), unordered;
        /// Video pipes: address protection per plane.
        VIG_SRC_ADDR_SW_STATUS: u32 = 0x2d074, array(4, 0x9000), unordered;
        /// Video pipes: prefetch options.
        VIG_CDP_CNTL: u32 = 0x2d078, array(4, 0x9000), unordered;
        /// Video pipes: decoder options.
        VIG_UBWC_STATIC_CTRL: u32 = 0x2d090, array(4, 0x9000), unordered;
        /// Video pipes: decimation, in the register named after the statistics window.
        VIG_UBWC_STATS_ROI: u32 = 0x2d098, array(4, 0x9000), unordered;
        /// Video pipes: exclusion rectangle enable.
        VIG_EXCL_REC_CTRL: u32 = 0x2d0b4, array(4, 0x9000), unordered;
        /// Video pipes: panel stacking.
        VIG_LINE_INSERTION_CTRL: u32 = 0x2d0c0, array(4, 0x9000), unordered;
        /// Video pipes: panel stacking height.
        VIG_LINE_INSERTION_OUT_SIZE: u32 = 0x2d0c4, array(4, 0x9000), unordered;
        /// Video pipes: decoder status and clear.
        VIG_UBWC_ERROR_STATUS: u32 = 0x2d0d0, array(4, 0x9000), unordered;
        /// Video pipes: matrix conversion enable.
        VIG_CSC_10_OP_MODE: u32 = 0x2d800, array(4, 0x9000), unordered;
        /// Video pipes: conversion matrix, two coefficients.
        VIG_CSC_COEFF_0: u32 = 0x2d804, array(4, 0x9000), unordered;
        /// Video pipes: conversion matrix, two coefficients.
        VIG_CSC_COEFF_1: u32 = 0x2d808, array(4, 0x9000), unordered;
        /// Video pipes: conversion matrix, two coefficients.
        VIG_CSC_COEFF_2: u32 = 0x2d80c, array(4, 0x9000), unordered;
        /// Video pipes: conversion matrix, two coefficients.
        VIG_CSC_COEFF_3: u32 = 0x2d810, array(4, 0x9000), unordered;
        /// Video pipes: conversion matrix, two coefficients.
        VIG_CSC_COEFF_4: u32 = 0x2d814, array(4, 0x9000), unordered;
        /// Video pipes: input limits of a component.
        VIG_CSC_PRE_CLAMP_0: u32 = 0x2d818, array(4, 0x9000), unordered;
        /// Video pipes: input limits of a component.
        VIG_CSC_PRE_CLAMP_1: u32 = 0x2d81c, array(4, 0x9000), unordered;
        /// Video pipes: input limits of a component.
        VIG_CSC_PRE_CLAMP_2: u32 = 0x2d820, array(4, 0x9000), unordered;
        /// Video pipes: output limits of a component.
        VIG_CSC_POST_CLAMP_0: u32 = 0x2d824, array(4, 0x9000), unordered;
        /// Video pipes: output limits of a component.
        VIG_CSC_POST_CLAMP_1: u32 = 0x2d828, array(4, 0x9000), unordered;
        /// Video pipes: output limits of a component.
        VIG_CSC_POST_CLAMP_2: u32 = 0x2d82c, array(4, 0x9000), unordered;
        /// Video pipes: input offset of a component.
        VIG_CSC_PRE_BIAS_0: u32 = 0x2d830, array(4, 0x9000), unordered;
        /// Video pipes: input offset of a component.
        VIG_CSC_PRE_BIAS_1: u32 = 0x2d834, array(4, 0x9000), unordered;
        /// Video pipes: input offset of a component.
        VIG_CSC_PRE_BIAS_2: u32 = 0x2d838, array(4, 0x9000), unordered;
        /// Video pipes: output offset of a component.
        VIG_CSC_POST_BIAS_0: u32 = 0x2d83c, array(4, 0x9000), unordered;
        /// Video pipes: output offset of a component.
        VIG_CSC_POST_BIAS_1: u32 = 0x2d840, array(4, 0x9000), unordered;
        /// Video pipes: output offset of a component.
        VIG_CSC_POST_BIAS_2: u32 = 0x2d844, array(4, 0x9000), unordered;
        /// Video pipes: scaler enable and filters.
        VIG_QSEED3_OP_MODE: u32 = 0x2e004, array(4, 0x9000), unordered;
        /// Video pipes: luma or RGB columns per output column.
        VIG_QSEED3_PHASE_STEP_Y_H: u32 = 0x2e010, array(4, 0x9000), unordered;
        /// Video pipes: luma or RGB lines per output line.
        VIG_QSEED3_PHASE_STEP_Y_V: u32 = 0x2e014, array(4, 0x9000), unordered;
        /// Video pipes: chroma columns per output column.
        VIG_QSEED3_PHASE_STEP_UV_H: u32 = 0x2e018, array(4, 0x9000), unordered;
        /// Video pipes: chroma lines per output line.
        VIG_QSEED3_PHASE_STEP_UV_V: u32 = 0x2e01c, array(4, 0x9000), unordered;
        /// Video pipes: samples loaded before the first output.
        VIG_QSEED3_PRELOAD: u32 = 0x2e020, array(4, 0x9000), unordered;
        /// Video pipes: luma or RGB source dimensions.
        VIG_QSEED3_SRC_SIZE_Y_RGB_A: u32 = 0x2e040, array(4, 0x9000), unordered;
        /// Video pipes: chroma source dimensions.
        VIG_QSEED3_SRC_SIZE_UV: u32 = 0x2e044, array(4, 0x9000), unordered;
        /// Video pipes: output dimensions.
        VIG_QSEED3_DST_SIZE: u32 = 0x2e048, array(4, 0x9000), unordered;
        /// Video pipes: weights of the detail filter.
        VIG_QSEED3_DE_LPF_BLEND: u32 = 0x2e064, array(4, 0x9000), unordered;
        /// Video pipes: first luma or RGB column.
        VIG_QSEED3_PHASE_INIT_Y_H: u32 = 0x2e090, array(4, 0x9000), unordered;
        /// Video pipes: first luma or RGB line.
        VIG_QSEED3_PHASE_INIT_Y_V: u32 = 0x2e094, array(4, 0x9000), unordered;
        /// Video pipes: first chroma column.
        VIG_QSEED3_PHASE_INIT_UV_H: u32 = 0x2e098, array(4, 0x9000), unordered;
        /// Video pipes: first chroma line.
        VIG_QSEED3_PHASE_INIT_UV_V: u32 = 0x2e09c, array(4, 0x9000), unordered;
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
        /// Row interleaving of a pair of mixers.
        MERGE_3D_MUX: u32 = 0x0016_4000, array(3, 0x1000), unordered;
        /// Merger enable.
        MERGE_3D_MODE: u32 = 0x0016_4004, array(3, 0x1000), unordered;
        /// WB2: pixel format.
        WB_DST_FORMAT: u32 = 0x0016_f000, unordered;
        /// WB2: compression.
        WB_DST_OP_MODE: u32 = 0x0016_f004, unordered;
        /// WB2: component order.
        WB_DST_PACK_PATTERN: u32 = 0x0016_f008, unordered;
        /// WB2: first plane address.
        WB_DST0_ADDR: u32 = 0x0016_f00c, unordered;
        /// WB2: second plane address.
        WB_DST1_ADDR: u32 = 0x0016_f010, unordered;
        /// WB2: third plane address.
        WB_DST2_ADDR: u32 = 0x0016_f014, unordered;
        /// WB2: fourth plane address.
        WB_DST3_ADDR: u32 = 0x0016_f018, unordered;
        /// WB2: pitches of planes zero and one.
        WB_DST_YSTRIDE0: u32 = 0x0016_f01c, unordered;
        /// WB2: pitches of planes two and three.
        WB_DST_YSTRIDE1: u32 = 0x0016_f020, unordered;
        /// WB2: bytes per clock of a rotation.
        WB_TS_WR_CLIENT: u32 = 0x0016_f040, unordered;
        /// WB2: compressed write options.
        WB_DST_WRITE_CONFIG: u32 = 0x0016_f048, unordered;
        /// WB2: written dimensions.
        WB_OUT_SIZE: u32 = 0x0016_f074, unordered;
        /// WB2: alpha of opaque pixels.
        WB_ALPHA_X_VALUE: u32 = 0x0016_f078, unordered;
        /// WB2: overflow threshold.
        WB_DANGER_LUT: u32 = 0x0016_f084, unordered;
        /// WB2: safe threshold.
        WB_SAFE_LUT: u32 = 0x0016_f088, unordered;
        /// WB2: danger and safe enable.
        WB_QOS_CTRL: u32 = 0x0016_f090, unordered;
        /// WB2: request priority low.
        WB_CREQ_LUT_0: u32 = 0x0016_f098, unordered;
        /// WB2: request priority high.
        WB_CREQ_LUT_1: u32 = 0x0016_f09c, unordered;
        /// WB2: ping-pong input.
        WB_MUX: u32 = 0x0016_f150, unordered;
        /// WB2: force-on gate.
        WB_CLK_CTRL: u32 = 0x0016_f178, unordered;
        /// WB2: address protection per plane.
        WB_DST_ADDR_SW_STATUS: u32 = 0x0016_f2b0, unordered;
        /// WB2: prefetch options.
        WB_CDP_CNTL: u32 = 0x0016_f2b4, unordered;
        /// WB2: image dimensions.
        WB_OUT_IMAGE_SIZE: u32 = 0x0016_f2c0, unordered;
        /// WB2: position in the image.
        WB_OUT_XY: u32 = 0x0016_f2c4, unordered;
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
        /// INTF0: timing engine enable.
        INTF0_TIMING_ENGINE_EN: u32 = 0x0018_e000;
        /// INTF0: active windows and early fetch.
        INTF0_CONFIG: u32 = 0x0018_e004, unordered;
        /// INTF0: line period and sync pulse.
        INTF0_HSYNC_CTL: u32 = 0x0018_e008, unordered;
        /// INTF0: frame period.
        INTF0_VSYNC_PERIOD_F0: u32 = 0x0018_e00c, unordered;
        /// INTF0: vertical sync pulse.
        INTF0_VSYNC_PULSE_WIDTH_F0: u32 = 0x0018_e014, unordered;
        /// INTF0: first displayed clock.
        INTF0_DISPLAY_V_START_F0: u32 = 0x0018_e01c, unordered;
        /// INTF0: last displayed clock.
        INTF0_DISPLAY_V_END_F0: u32 = 0x0018_e024, unordered;
        /// INTF0: first active clock.
        INTF0_ACTIVE_V_START_F0: u32 = 0x0018_e02c, unordered;
        /// INTF0: last active clock.
        INTF0_ACTIVE_V_END_F0: u32 = 0x0018_e034, unordered;
        /// INTF0: displayed columns.
        INTF0_DISPLAY_HCTL: u32 = 0x0018_e03c, unordered;
        /// INTF0: active columns.
        INTF0_ACTIVE_HCTL: u32 = 0x0018_e040, unordered;
        /// INTF0: border color.
        INTF0_BORDER_COLOR: u32 = 0x0018_e044, unordered;
        /// INTF0: color without input.
        INTF0_UNDERFLOW_COLOR: u32 = 0x0018_e048, unordered;
        /// INTF0: sync skew.
        INTF0_HSYNC_SKEW: u32 = 0x0018_e04c, unordered;
        /// INTF0: sync polarities.
        INTF0_POLARITY_CTL: u32 = 0x0018_e050, unordered;
        /// INTF0: data window and wide output.
        INTF0_CONFIG2: u32 = 0x0018_e060, unordered;
        /// INTF0: columns with data.
        INTF0_DISPLAY_DATA_HCTL: u32 = 0x0018_e064, unordered;
        /// INTF0: columns with compressed data.
        INTF0_ACTIVE_DATA_HCTL: u32 = 0x0018_e068, unordered;
        /// INTF0: component depth.
        INTF0_PANEL_FORMAT: u32 = 0x0018_e090, unordered;
        /// INTF0: counter enable.
        INTF0_FRAME_LINE_COUNT_EN: u32 = 0x0018_e0a8, unordered;
        /// INTF0: frame counter.
        INTF0_FRAME_COUNT: u32 = 0x0018_e0ac, unordered;
        /// INTF0: line counter.
        INTF0_LINE_COUNT: u32 = 0x0018_e0b0, unordered;
        /// INTF0: signal to the vote client.
        INTF0_RSCC_PANIC_CTRL: u32 = 0x0018_e0d0, unordered;
        /// INTF0: line of the signal.
        INTF0_RSCC_PANIC_LEVEL: u32 = 0x0018_e0d4, unordered;
        /// INTF0: first line of a stretched front porch.
        INTF0_RSCC_PANIC_EXT_VFP_START: u32 = 0x0018_e0d8, unordered;
        /// INTF0: ping-pong input.
        INTF0_MUX: u32 = 0x0018_e25c, unordered;
        /// INTF0: underflow counter.
        INTF0_UNDERRUN_COUNT: u32 = 0x0018_e268, unordered;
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
        /// Outstanding writes, four clients in a word.
        VBIF_IN_WR_LIM_CONF0: u32 = 0x00c0, array(4, 4), unordered;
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
