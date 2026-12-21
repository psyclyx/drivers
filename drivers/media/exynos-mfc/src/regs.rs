//! MFC firmware and video engine registers. Linux exynos/mfc/mfc_regs.h.
//! Offsets are relative to the codec aperture. Repeated addresses are
//! grouped by the first register in each table.

use pablo_votf::regs as votf;

hw::regs! {
    /// MFC register aperture.
    pub map MFC {
        /// Start or halt the firmware processor.
        RISC_ON: u32 = 0x000;
        /// Controller interrupt pending, cleared by writing zero.
        RISC2HOST_INT: u32 = 0x03c, unordered;
        /// Ordered command doorbell.
        HOST2RISC_INT: u32 = 0x044;
        /// Legacy firmware base.
        RISC_BASE_ADDRESS: u32 = 0x054, unordered;
        /// Normal-world firmware base on split-security revisions.
        RISC_NONSECURE_BASE_ADDR: u32 = 0x068, unordered;
        /// Firmware clock enables.
        MFC_FW_CLOCK: u32 = 0x1060, unordered;
        /// Soft reset control for the processing engines.
        MFC_RESET: u32 = 0x1070, unordered;
        /// Host command and optional cache flush request.
        HOST2RISC_CMD: u32 = 0x1100, unordered;
        /// Firmware interrupt reason.
        RISC2HOST_CMD: u32 = 0x1104, unordered;
        /// Outstanding bus transactions.
        MFC_BUS_STATUS: u32 = 0x7018, unordered;
        /// Pending reads.
        MFC_RPEND: u32 = 0x7028, unordered;
        /// Pending writes.
        MFC_WPEND: u32 = 0x702c, unordered;
        /// Bus reset request and acknowledgement.
        MFC_BUS_RESET_CTRL: u32 = 0x7110, unordered;
        /// Gate the core after sleep or deinitialization.
        MFC_OFF: u32 = 0x7120, unordered;
        /// Internal engine state.
        MFC_STATE: u32 = 0x7124, unordered;
        /// Firmware build date and variant.
        FW_VERSION: u32 = 0xf000, unordered;
        /// Instance selected for the next command.
        INSTANCE_ID: u32 = 0xf008, unordered;
        /// Elementary stream ID and context initialization flag.
        CODEC_TYPE: u32 = 0xf00c, unordered;
        /// System or instance context address.
        CONTEXT_MEM_ADDR: u32 = 0xf014, unordered;
        /// System or instance context capacity.
        CONTEXT_MEM_SIZE: u32 = 0xf018, unordered;
        /// Shared memory address.
        SHARED_MEM_ADDR: u32 = 0xf01c, unordered;
        /// Raw surface format and memory compression.
        PIXEL_FORMAT: u32 = 0xf020, unordered;
        /// Auxiliary metadata transfer selection.
        METADATA_ENABLE: u32 = 0xf024, unordered;
        /// Core IP version reported during system initialization.
        MFC_VERSION: u32 = 0xf028, unordered;
        /// Firmware diagnostic control.
        DBG_INFO_ENABLE: u32 = 0xf02c, unordered;
        /// Diagnostic buffer address.
        DBG_BUFFER_ADDR: u32 = 0xf030, unordered;
        /// Diagnostic buffer capacity.
        DBG_BUFFER_SIZE: u32 = 0xf034, unordered;
        /// Codec engine controls, including camera and protected mode.
        CODEC_CONTROL: u32 = 0xf038, unordered;
        /// Firmware command cycle limit.
        TIMEOUT_VALUE: u32 = 0xf03c, unordered;
        /// Header engine shared memory address.
        HED_SHARED_MEM_ADDR: u32 = 0xf040, unordered;
        /// NAL queue command ring base.
        NAL_QUEUE_INPUT_ADDR: u32 = 0xf044, unordered;
        /// Command ring bytes, excluding padding.
        NAL_QUEUE_INPUT_SIZE: u32 = 0xf048, unordered;
        /// NAL queue response ring base.
        NAL_QUEUE_OUTPUT_ADDR: u32 = 0xf04c, unordered;
        /// Response ring bytes, excluding padding.
        NAL_QUEUE_OUTPUT_SIZE: u32 = 0xf050, unordered;
        /// Ordered cumulative NAL command count.
        NAL_QUEUE_INPUT_COUNT: u32 = 0xf054;
        /// Instance ID returned by the firmware.
        RET_INSTANCE_ID: u32 = 0xf070, unordered;
        /// Error and warning halves.
        ERROR_CODE: u32 = 0xf074, unordered;
        /// Written diagnostic byte count.
        DBG_BUFFER_OUTPUT_SIZE: u32 = 0xf078, unordered;
        /// Metadata write status.
        METADATA_STATUS: u32 = 0xf07c, unordered;
        /// Firmware progress counter.
        DBG_INFO_STAGE_COUNTER: u32 = 0xf088, unordered;
        /// Completed NAL response count.
        NAL_QUEUE_OUTPUT_COUNT: u32 = 0xf08c, unordered;
        /// Commands consumed by firmware.
        NAL_QUEUE_INPUT_EXE_COUNT: u32 = 0xf090, unordered;
        /// Queue engine diagnostics.
        NAL_QUEUE_INFO: u32 = 0xf094, unordered;
        /// Ready bits for direct and queued operation.
        FIRMWARE_STATUS_INFO: u32 = 0xf0a4, unordered;
        /// Decoder CRC control.
        D_CRC_CTRL: u32 = 0xf0b0, unordered;
        /// Decoder decoding options.
        D_DEC_OPTIONS: u32 = 0xf0b4, unordered;
        /// Decoder display delay.
        D_DISPLAY_DELAY: u32 = 0xf0b8, unordered;
        /// Decoder set frame width.
        D_SET_FRAME_WIDTH: u32 = 0xf0bc, unordered;
        /// Decoder set frame height.
        D_SET_FRAME_HEIGHT: u32 = 0xf0c0, unordered;
        /// Decoder SEI enable.
        D_SEI_ENABLE: u32 = 0xf0c4, unordered;
        /// Decoder force pixel val.
        D_FORCE_PIXEL_VAL: u32 = 0xf0c8, unordered;
        /// Decoder minimum number of DPB.
        D_MIN_NUM_DPB: u32 = 0xf0f0, unordered;
        /// Decoder minimum first plane DPB size.
        D_MIN_FIRST_PLANE_DPB_SIZE: u32 = 0xf0f4, unordered;
        /// Decoder minimum second plane DPB size.
        D_MIN_SECOND_PLANE_DPB_SIZE: u32 = 0xf0f8, unordered;
        /// Decoder minimum third plane DPB size.
        D_MIN_THIRD_PLANE_DPB_SIZE: u32 = 0xf0fc, unordered;
        /// Decoder minimum number of motion vector.
        D_MIN_NUM_MV: u32 = 0xf100, unordered;
        /// Decoder MVC number of views.
        D_MVC_NUM_VIEWS: u32 = 0xf104, unordered;
        /// Decoder minimum scratch buffer size.
        D_MIN_SCRATCH_BUFFER_SIZE: u32 = 0xf108, unordered;
        /// Decoder minimum first plane two-bit DPB size.
        D_MIN_FIRST_PLANE_2BIT_DPB_SIZE: u32 = 0xf10c, unordered;
        /// Decoder minimum second plane two-bit DPB size.
        D_MIN_SECOND_PLANE_2BIT_DPB_SIZE: u32 = 0xf110, unordered;
        /// Decoder post filter luma DPB 0.
        D_POST_FILTER_LUMA_DPB0: u32 = 0xf120, unordered;
        /// Decoder post filter luma DPB 1.
        D_POST_FILTER_LUMA_DPB1: u32 = 0xf124, unordered;
        /// Decoder post filter chroma DPB 0.
        D_POST_FILTER_CHROMA_DPB0: u32 = 0xf128, unordered;
        /// Decoder post filter chroma DPB 1.
        D_POST_FILTER_CHROMA_DPB1: u32 = 0xf12c, unordered;
        /// Decoder number of DPB.
        D_NUM_DPB: u32 = 0xf130, unordered;
        /// Decoder number of motion vector.
        D_NUM_MV: u32 = 0xf134, unordered;
        /// Decoder first plane DPB stride size.
        D_FIRST_PLANE_DPB_STRIDE_SIZE: u32 = 0xf138, unordered;
        /// Decoder second plane DPB stride size.
        D_SECOND_PLANE_DPB_STRIDE_SIZE: u32 = 0xf13c, unordered;
        /// Decoder third plane DPB stride size.
        D_THIRD_PLANE_DPB_STRIDE_SIZE: u32 = 0xf140, unordered;
        /// Decoder first plane DPB size.
        D_FIRST_PLANE_DPB_SIZE: u32 = 0xf144, unordered;
        /// Decoder second plane DPB size.
        D_SECOND_PLANE_DPB_SIZE: u32 = 0xf148, unordered;
        /// Decoder third plane DPB size.
        D_THIRD_PLANE_DPB_SIZE: u32 = 0xf14c, unordered;
        /// Decoder motion vector buffer size.
        D_MV_BUFFER_SIZE: u32 = 0xf150, unordered;
        /// Decoder initial buffer options.
        D_INIT_BUFFER_OPTIONS: u32 = 0xf154, unordered;
        /// First-plane address by decoder picture index.
        D_FIRST_PLANE_DPB0: u32 = 0xf160, array(64, 4), unordered;
        /// Second-plane address by decoder picture index.
        D_SECOND_PLANE_DPB0: u32 = 0xf260, array(64, 4), unordered;
        /// Third-plane address by decoder picture index.
        D_THIRD_PLANE_DPB0: u32 = 0xf360, array(64, 4), unordered;
        /// Motion vector address by buffer index.
        D_MV_BUFFER0: u32 = 0xf460, array(56, 4), unordered;
        /// Decoder AXI read attr0 SLC.
        D_AXI_RD_ATTR0_SLC: u32 = 0xf540, unordered;
        /// Decoder AXI write attr0 SLC.
        D_AXI_WR_ATTR0_SLC: u32 = 0xf544, unordered;
        /// Decoder AXI read attr1 SLC.
        D_AXI_RD_ATTR1_SLC: u32 = 0xf548, unordered;
        /// Decoder AXI write attr1 SLC.
        D_AXI_WR_ATTR1_SLC: u32 = 0xf54c, unordered;
        /// Decoder reference index AXI read SLC.
        D_REF_IDX_AXI_RD_SLC: u32 = 0xf550, unordered;
        /// Decoder loop filter pixel posx SLC.
        D_LF_PIXEL_POSX_SLC: u32 = 0xf554, unordered;
        /// Decoder loop filter pixel posy SLC.
        D_LF_PIXEL_POSY_SLC: u32 = 0xf558, unordered;
        /// Decoder scratch buffer address.
        D_SCRATCH_BUFFER_ADDR: u32 = 0xf560, unordered;
        /// Decoder scratch buffer size.
        D_SCRATCH_BUFFER_SIZE: u32 = 0xf564, unordered;
        /// Decoder metadata buffer address.
        D_METADATA_BUFFER_ADDR: u32 = 0xf568, unordered;
        /// Decoder metadata buffer size.
        D_METADATA_BUFFER_SIZE: u32 = 0xf56c, unordered;
        /// Decoder static buffer address.
        D_STATIC_BUFFER_ADDR: u32 = 0xf570, unordered;
        /// Decoder static buffer size.
        D_STATIC_BUFFER_SIZE: u32 = 0xf574, unordered;
        /// Decoder first plane two-bit DPB size.
        D_FIRST_PLANE_2BIT_DPB_SIZE: u32 = 0xf578, unordered;
        /// Decoder second plane two-bit DPB size.
        D_SECOND_PLANE_2BIT_DPB_SIZE: u32 = 0xf57c, unordered;
        /// Decoder first plane two-bit DPB stride size.
        D_FIRST_PLANE_2BIT_DPB_STRIDE_SIZE: u32 = 0xf580, unordered;
        /// Decoder second plane two-bit DPB stride size.
        D_SECOND_PLANE_2BIT_DPB_STRIDE_SIZE: u32 = 0xf584, unordered;
        /// Decoder NAL start options.
        D_NAL_START_OPTIONS: u32 = 0xf5ac, unordered;
        /// Decoder CPB buffer address.
        D_CPB_BUFFER_ADDR: u32 = 0xf5b0, unordered;
        /// Decoder CPB buffer size.
        D_CPB_BUFFER_SIZE: u32 = 0xf5b4, unordered;
        /// Decoder available DPB mask upper.
        D_AVAILABLE_DPB_FLAG_UPPER: u32 = 0xf5b8, unordered;
        /// Decoder available DPB mask lower.
        D_AVAILABLE_DPB_FLAG_LOWER: u32 = 0xf5bc, unordered;
        /// Decoder CPB buffer offset.
        D_CPB_BUFFER_OFFSET: u32 = 0xf5c0, unordered;
        /// Decoder slice interface enable.
        D_SLICE_IF_ENABLE: u32 = 0xf5c4, unordered;
        /// Decoder picture tag.
        D_PICTURE_TAG: u32 = 0xf5c8, unordered;
        /// Decoder stream data size.
        D_STREAM_DATA_SIZE: u32 = 0xf5d0, unordered;
        /// Decoder dynamic DPB mask upper.
        D_DYNAMIC_DPB_FLAG_UPPER: u32 = 0xf5d4, unordered;
        /// Decoder dynamic DPB mask lower.
        D_DYNAMIC_DPB_FLAG_LOWER: u32 = 0xf5d8, unordered;
        /// Decoder display frame width.
        D_DISPLAY_FRAME_WIDTH: u32 = 0xf600, unordered;
        /// Decoder display frame height.
        D_DISPLAY_FRAME_HEIGHT: u32 = 0xf604, unordered;
        /// Decoder display status.
        D_DISPLAY_STATUS: u32 = 0xf608, unordered;
        /// Decoder display first plane address.
        D_DISPLAY_FIRST_PLANE_ADDR: u32 = 0xf60c, unordered;
        /// Decoder display second plane address.
        D_DISPLAY_SECOND_PLANE_ADDR: u32 = 0xf610, unordered;
        /// Decoder display third plane address.
        D_DISPLAY_THIRD_PLANE_ADDR: u32 = 0xf614, unordered;
        /// Decoder display frame type.
        D_DISPLAY_FRAME_TYPE: u32 = 0xf618, unordered;
        /// Decoder display crop info1.
        D_DISPLAY_CROP_INFO1: u32 = 0xf61c, unordered;
        /// Decoder display crop info2.
        D_DISPLAY_CROP_INFO2: u32 = 0xf620, unordered;
        /// Decoder display picture profile.
        D_DISPLAY_PICTURE_PROFILE: u32 = 0xf624, unordered;
        /// Decoder display first plane CRC.
        D_DISPLAY_FIRST_PLANE_CRC: u32 = 0xf628, unordered;
        /// Decoder display second plane CRC.
        D_DISPLAY_SECOND_PLANE_CRC: u32 = 0xf62c, unordered;
        /// Decoder display third plane CRC.
        D_DISPLAY_THIRD_PLANE_CRC: u32 = 0xf630, unordered;
        /// Decoder display aspect ratio.
        D_DISPLAY_ASPECT_RATIO: u32 = 0xf634, unordered;
        /// Decoder display extended aspect ratio.
        D_DISPLAY_EXTENDED_AR: u32 = 0xf638, unordered;
        /// Decoder decoded frame width.
        D_DECODED_FRAME_WIDTH: u32 = 0xf63c, unordered;
        /// Decoder decoded frame height.
        D_DECODED_FRAME_HEIGHT: u32 = 0xf640, unordered;
        /// Decoder decoded status.
        D_DECODED_STATUS: u32 = 0xf644, unordered;
        /// Decoder decoded first plane address.
        D_DECODED_FIRST_PLANE_ADDR: u32 = 0xf648, unordered;
        /// Decoder decoded second plane address.
        D_DECODED_SECOND_PLANE_ADDR: u32 = 0xf64c, unordered;
        /// Decoder decoded third plane address.
        D_DECODED_THIRD_PLANE_ADDR: u32 = 0xf650, unordered;
        /// Decoder decoded frame type.
        D_DECODED_FRAME_TYPE: u32 = 0xf654, unordered;
        /// Decoder decoded crop info1.
        D_DECODED_CROP_INFO1: u32 = 0xf658, unordered;
        /// Decoder decoded crop info2.
        D_DECODED_CROP_INFO2: u32 = 0xf65c, unordered;
        /// Decoder decoded picture profile.
        D_DECODED_PICTURE_PROFILE: u32 = 0xf660, unordered;
        /// Decoder decoded NAL size.
        D_DECODED_NAL_SIZE: u32 = 0xf664, unordered;
        /// Decoder decoded first plane CRC.
        D_DECODED_FIRST_PLANE_CRC: u32 = 0xf668, unordered;
        /// Decoder decoded second plane CRC.
        D_DECODED_SECOND_PLANE_CRC: u32 = 0xf66c, unordered;
        /// Decoder decoded third plane CRC.
        D_DECODED_THIRD_PLANE_CRC: u32 = 0xf670, unordered;
        /// Decoder returned picture tag top.
        D_RET_PICTURE_TAG_TOP: u32 = 0xf674, unordered;
        /// Decoder returned picture tag bot.
        D_RET_PICTURE_TAG_BOT: u32 = 0xf678, unordered;
        /// Decoder returned picture time top.
        D_RET_PICTURE_TIME_TOP: u32 = 0xf67c, unordered;
        /// Decoder returned picture time bot.
        D_RET_PICTURE_TIME_BOT: u32 = 0xf680, unordered;
        /// Decoder chroma format.
        D_CHROMA_FORMAT: u32 = 0xf684, unordered;
        /// Decoder VC-1 information.
        D_VC1_INFO: u32 = 0xf688, unordered;
        /// Decoder MPEG-4 information.
        D_MPEG4_INFO: u32 = 0xf68c, unordered;
        /// Decoder H.264 information.
        D_H264_INFO: u32 = 0xf690, unordered;
        /// Decoder HEVC information.
        D_HEVC_INFO: u32 = 0xf6a0, unordered;
        /// Decoder VP9 information.
        D_VP9_INFO: u32 = 0xf6a4, unordered;
        /// Decoder BPG information.
        D_BPG_INFO: u32 = 0xf6a8, unordered;
        /// Decoder AV1 information.
        D_AV1_INFO: u32 = 0xf6ac, unordered;
        /// Decoder metadata address concealed macroblock.
        D_METADATA_ADDR_CONCEALED_MB: u32 = 0xf6b0, unordered;
        /// Decoder metadata size concealed macroblock.
        D_METADATA_SIZE_CONCEALED_MB: u32 = 0xf6b4, unordered;
        /// Decoder metadata address VC-1 param.
        D_METADATA_ADDR_VC1_PARAM: u32 = 0xf6b8, unordered;
        /// Decoder metadata size VC-1 param.
        D_METADATA_SIZE_VC1_PARAM: u32 = 0xf6bc, unordered;
        /// Decoder metadata address SEI NAL.
        D_METADATA_ADDR_SEI_NAL: u32 = 0xf6c0, unordered;
        /// Decoder metadata size SEI NAL.
        D_METADATA_SIZE_SEI_NAL: u32 = 0xf6c4, unordered;
        /// Decoder metadata address VUI.
        D_METADATA_ADDR_VUI: u32 = 0xf6c8, unordered;
        /// Decoder metadata size VUI.
        D_METADATA_SIZE_VUI: u32 = 0xf6cc, unordered;
        /// Decoder metadata address MVC VUI.
        D_METADATA_ADDR_MVCVUI: u32 = 0xf6d0, unordered;
        /// Decoder metadata size MVC VUI.
        D_METADATA_SIZE_MVCVUI: u32 = 0xf6d4, unordered;
        /// Decoder MVC view ID.
        D_MVC_VIEW_ID: u32 = 0xf6d8, unordered;
        /// Decoder SEI avail.
        D_SEI_AVAIL: u32 = 0xf6dc, unordered;
        /// Decoder frame pack arrgment ID.
        D_FRAME_PACK_ARRGMENT_ID: u32 = 0xf6e0, unordered;
        /// Decoder frame pack SEI information.
        D_FRAME_PACK_SEI_INFO: u32 = 0xf6e4, unordered;
        /// Decoder frame pack grid pos.
        D_FRAME_PACK_GRID_POS: u32 = 0xf6e8, unordered;
        /// Decoder display recovery SEI information.
        D_DISPLAY_RECOVERY_SEI_INFO: u32 = 0xf6ec, unordered;
        /// Decoder decoded recovery SEI information.
        D_DECODED_RECOVERY_SEI_INFO: u32 = 0xf6f0, unordered;
        /// Decoder display first plane two-bit CRC.
        D_DISPLAY_FIRST_PLANE_2BIT_CRC: u32 = 0xf6fc, unordered;
        /// Decoder display second plane two-bit CRC.
        D_DISPLAY_SECOND_PLANE_2BIT_CRC: u32 = 0xf700, unordered;
        /// Decoder decoded first plane two-bit CRC.
        D_DECODED_FIRST_PLANE_2BIT_CRC: u32 = 0xf704, unordered;
        /// Decoder decoded second plane two-bit CRC.
        D_DECODED_SECOND_PLANE_2BIT_CRC: u32 = 0xf708, unordered;
        /// Decoder video signal type.
        D_VIDEO_SIGNAL_TYPE: u32 = 0xf70c, unordered;
        /// Decoder content light level information SEI.
        D_CONTENT_LIGHT_LEVEL_INFO_SEI: u32 = 0xf710, unordered;
        /// Decoder mastering display colour volume SEI 0.
        D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_0: u32 = 0xf714, array(2, 4), unordered;
        /// Decoder used DPB mask upper.
        D_USED_DPB_FLAG_UPPER: u32 = 0xf720, unordered;
        /// Decoder used DPB mask lower.
        D_USED_DPB_FLAG_LOWER: u32 = 0xf724, unordered;
        /// Decoder mastering display colour volume SEI 2.
        D_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_2: u32 = 0xf728, array(4, 4), unordered;
        /// Decoder black bar start pos.
        D_BLACK_BAR_START_POS: u32 = 0xf738, unordered;
        /// Decoder black bar image size.
        D_BLACK_BAR_IMAGE_SIZE: u32 = 0xf73c, unordered;
        /// Decoder payload type.
        D_PAYLOAD_TYPE: u32 = 0xf770, unordered;
        /// Decoder payload size.
        D_PAYLOAD_SIZE: u32 = 0xf774, unordered;
        /// Encoder cropped frame width.
        E_CROPPED_FRAME_WIDTH: u32 = 0xf778, unordered;
        /// Encoder cropped frame height.
        E_CROPPED_FRAME_HEIGHT: u32 = 0xf77c, unordered;
        /// Encoder frame crop offset.
        E_FRAME_CROP_OFFSET: u32 = 0xf780, unordered;
        /// Encoder encoding options.
        E_ENC_OPTIONS: u32 = 0xf784, unordered;
        /// Encoder picture profile.
        E_PICTURE_PROFILE: u32 = 0xf788, unordered;
        /// Encoder VBV buffer size.
        E_VBV_BUFFER_SIZE: u32 = 0xf78c, unordered;
        /// Encoder VBV initial delay.
        E_VBV_INIT_DELAY: u32 = 0xf790, unordered;
        /// Encoder fixed picture QP.
        E_FIXED_PICTURE_QP: u32 = 0xf794, unordered;
        /// Encoder rate control configuration.
        E_RC_CONFIG: u32 = 0xf798, unordered;
        /// Encoder rate control QP bound.
        E_RC_QP_BOUND: u32 = 0xf79c, unordered;
        /// Encoder rate control QP bound pb.
        E_RC_QP_BOUND_PB: u32 = 0xf7a0, unordered;
        /// Encoder rate control mode.
        E_RC_MODE: u32 = 0xf7a4, unordered;
        /// Encoder macroblock rate control configuration.
        E_MB_RC_CONFIG: u32 = 0xf7a8, unordered;
        /// Encoder padding control.
        E_PADDING_CTRL: u32 = 0xf7ac, unordered;
        /// Encoder air threshold.
        E_AIR_THRESHOLD: u32 = 0xf7b0, unordered;
        /// Encoder motion vector hor range.
        E_MV_HOR_RANGE: u32 = 0xf7b4, unordered;
        /// Encoder motion vector ver range.
        E_MV_VER_RANGE: u32 = 0xf7b8, unordered;
        /// Encoder high quality mode.
        E_HIGH_QUALITY_MODE: u32 = 0xf7c0, unordered;
        /// Encoder video signal type.
        E_VIDEO_SIGNAL_TYPE: u32 = 0xf7c4, unordered;
        /// Encoder SAO weight0.
        E_SAO_WEIGHT0: u32 = 0xf7c8, unordered;
        /// Encoder SAO weight1.
        E_SAO_WEIGHT1: u32 = 0xf7cc, unordered;
        /// Encoder number of DPB.
        E_NUM_DPB: u32 = 0xf890, unordered;
        /// Encoder minimum scratch buffer size.
        E_MIN_SCRATCH_BUFFER_SIZE: u32 = 0xf894, unordered;
        /// Encoder minimum luma DPB size.
        E_MIN_LUMA_DPB_SIZE: u32 = 0xf898, unordered;
        /// Encoder minimum chroma DPB size.
        E_MIN_CHROMA_DPB_SIZE: u32 = 0xf89c, unordered;
        /// Encoder AXI read attr0 SLC.
        E_AXI_RD_ATTR0_SLC: u32 = 0xf8a4, unordered;
        /// Encoder AXI write attr0 SLC.
        E_AXI_WR_ATTR0_SLC: u32 = 0xf8a8, unordered;
        /// Encoder AXI read attr1 SLC.
        E_AXI_RD_ATTR1_SLC: u32 = 0xf8ac, unordered;
        /// Encoder AXI write attr1 SLC.
        E_AXI_WR_ATTR1_SLC: u32 = 0xf8b0, unordered;
        /// Encoder reference index AXI read SLC.
        E_REF_IDX_AXI_RD_SLC: u32 = 0xf8b4, unordered;
        /// Encoder loop filter pixel posx SLC.
        E_LF_PIXEL_POSX_SLC: u32 = 0xf8b8, unordered;
        /// Encoder loop filter pixel posy SLC.
        E_LF_PIXEL_POSY_SLC: u32 = 0xf8bc, unordered;
        /// Encoder reconstruction luma addresses.
        E_LUMA_DPB: u32 = 0xf8c0, array(17, 4), unordered;
        /// Encoder reconstruction chroma addresses.
        E_CHROMA_DPB: u32 = 0xf904, array(17, 4), unordered;
        /// Motion estimation buffer addresses.
        E_ME_BUFFER: u32 = 0xf948, array(17, 4), unordered;
        /// Encoder scratch buffer address.
        E_SCRATCH_BUFFER_ADDR: u32 = 0xf98c, unordered;
        /// Encoder scratch buffer size.
        E_SCRATCH_BUFFER_SIZE: u32 = 0xf990, unordered;
        /// Encoder temporal motion vector buffer0.
        E_TMV_BUFFER0: u32 = 0xf994, unordered;
        /// Encoder temporal motion vector buffer1.
        E_TMV_BUFFER1: u32 = 0xf998, unordered;
        /// Encoder intra refresh buffer address.
        E_IR_BUFFER_ADDR: u32 = 0xf99c, unordered;
        /// Encoder source virtual OTF buf index.
        E_SOURCE_VOTF_BUF_INDEX: u32 = 0xf9cc, unordered;
        /// Encoder source first two-bit address.
        E_SOURCE_FIRST_2BIT_ADDR: u32 = 0xf9d0, unordered;
        /// Encoder source second two-bit address.
        E_SOURCE_SECOND_2BIT_ADDR: u32 = 0xf9d4, unordered;
        /// Encoder source first two-bit stride.
        E_SOURCE_FIRST_2BIT_STRIDE: u32 = 0xf9d8, unordered;
        /// Encoder source second two-bit stride.
        E_SOURCE_SECOND_2BIT_STRIDE: u32 = 0xf9dc, unordered;
        /// Encoder source first address.
        E_SOURCE_FIRST_ADDR: u32 = 0xf9e0, unordered;
        /// Encoder source second address.
        E_SOURCE_SECOND_ADDR: u32 = 0xf9e4, unordered;
        /// Encoder source third address.
        E_SOURCE_THIRD_ADDR: u32 = 0xf9e8, unordered;
        /// Encoder source first stride.
        E_SOURCE_FIRST_STRIDE: u32 = 0xf9ec, unordered;
        /// Encoder source second stride.
        E_SOURCE_SECOND_STRIDE: u32 = 0xf9f0, unordered;
        /// Encoder source third stride.
        E_SOURCE_THIRD_STRIDE: u32 = 0xf9f4, unordered;
        /// Encoder stream buffer address.
        E_STREAM_BUFFER_ADDR: u32 = 0xf9f8, unordered;
        /// Encoder stream buffer size.
        E_STREAM_BUFFER_SIZE: u32 = 0xf9fc, unordered;
        /// Encoder ROI buffer address.
        E_ROI_BUFFER_ADDR: u32 = 0xfa00, unordered;
        /// Encoder param change.
        E_PARAM_CHANGE: u32 = 0xfa04, unordered;
        /// Encoder intra refresh size.
        E_IR_SIZE: u32 = 0xfa08, unordered;
        /// Encoder GOP configuration.
        E_GOP_CONFIG: u32 = 0xfa0c, unordered;
        /// Encoder mslice mode.
        E_MSLICE_MODE: u32 = 0xfa10, unordered;
        /// Encoder mslice size macroblock.
        E_MSLICE_SIZE_MB: u32 = 0xfa14, unordered;
        /// Encoder mslice size bits.
        E_MSLICE_SIZE_BITS: u32 = 0xfa18, unordered;
        /// Encoder frame insertion.
        E_FRAME_INSERTION: u32 = 0xfa1c, unordered;
        /// Encoder rate control frame rate.
        E_RC_FRAME_RATE: u32 = 0xfa20, unordered;
        /// Encoder rate control bit rate.
        E_RC_BIT_RATE: u32 = 0xfa24, unordered;
        /// Encoder rate control ROI control.
        E_RC_ROI_CTRL: u32 = 0xfa2c, unordered;
        /// Encoder picture tag.
        E_PICTURE_TAG: u32 = 0xfa30, unordered;
        /// Encoder bit count enable.
        E_BIT_COUNT_ENABLE: u32 = 0xfa34, unordered;
        /// Encoder maximum bit count.
        E_MAX_BIT_COUNT: u32 = 0xfa38, unordered;
        /// Encoder minimum bit count.
        E_MIN_BIT_COUNT: u32 = 0xfa3c, unordered;
        /// Encoder metadata buffer address.
        E_METADATA_BUFFER_ADDR: u32 = 0xfa40, unordered;
        /// Encoder metadata buffer size.
        E_METADATA_BUFFER_SIZE: u32 = 0xfa44, unordered;
        /// Encoder encoding order time information.
        E_ENCODING_ORDER_TIME_INFO: u32 = 0xfa50, unordered;
        /// Encoder encoding order information.
        E_ENCODING_ORDER_INFO: u32 = 0xfa54, unordered;
        /// Encoder stream buffer offset.
        E_STREAM_BUFFER_OFFSET: u32 = 0xfa58, unordered;
        /// Encoder GOP config2.
        E_GOP_CONFIG2: u32 = 0xfa5c, unordered;
        /// Encoder weight for weighted prediction.
        E_WEIGHT_FOR_WEIGHTED_PREDICTION: u32 = 0xfa60, unordered;
        /// Encoder time stamp delta.
        E_TIME_STAMP_DELTA: u32 = 0xfa68, unordered;
        /// Encoder encoded source first address.
        E_ENCODED_SOURCE_FIRST_ADDR: u32 = 0xfa70, unordered;
        /// Encoder encoded source second address.
        E_ENCODED_SOURCE_SECOND_ADDR: u32 = 0xfa74, unordered;
        /// Encoder encoded source third address.
        E_ENCODED_SOURCE_THIRD_ADDR: u32 = 0xfa78, unordered;
        /// Encoder stream size.
        E_STREAM_SIZE: u32 = 0xfa80, unordered;
        /// Encoder slice type.
        E_SLICE_TYPE: u32 = 0xfa84, unordered;
        /// Encoder picture count.
        E_PICTURE_COUNT: u32 = 0xfa88, unordered;
        /// Encoder returned picture tag.
        E_RET_PICTURE_TAG: u32 = 0xfa8c, unordered;
        /// Encoder recon luma DPB address.
        E_RECON_LUMA_DPB_ADDR: u32 = 0xfa9c, unordered;
        /// Encoder recon chroma DPB address.
        E_RECON_CHROMA_DPB_ADDR: u32 = 0xfaa0, unordered;
        /// Encoder metadata address encoding slice.
        E_METADATA_ADDR_ENC_SLICE: u32 = 0xfaa4, unordered;
        /// Encoder metadata size encoding slice.
        E_METADATA_SIZE_ENC_SLICE: u32 = 0xfaa8, unordered;
        /// Encoder sum skip macroblock.
        E_SUM_SKIP_MB: u32 = 0xfaac, unordered;
        /// Encoder sum intra macroblock.
        E_SUM_INTRA_MB: u32 = 0xfab0, unordered;
        /// Encoder sum zero motion vector macroblock.
        E_SUM_ZERO_MV_MB: u32 = 0xfab4, unordered;
        /// Encoder NAL done information.
        E_NAL_DONE_INFO: u32 = 0xfaec, unordered;
        /// Encoder MPEG-4 options.
        E_MPEG4_OPTIONS: u32 = 0xfb10, unordered;
        /// Encoder MPEG-4 hec period.
        E_MPEG4_HEC_PERIOD: u32 = 0xfb14, unordered;
        /// Encoder BPG options.
        E_BPG_OPTIONS: u32 = 0xfb1c, unordered;
        /// Encoder BPG extension ctb QP control.
        E_BPG_EXT_CTB_QP_CTRL: u32 = 0xfb20, unordered;
        /// Encoder BPG chroma QP offset.
        E_BPG_CHROMA_QP_OFFSET: u32 = 0xfb24, unordered;
        /// Encoder BPG extension data size.
        E_BPG_EXTENSION_DATA_SIZE: u32 = 0xfb28, unordered;
        /// Encoder H.264 hd SVC extension 0.
        E_H264_HD_SVC_EXTENSION_0: u32 = 0xfb44, unordered;
        /// Encoder H.264 hd SVC extension 1.
        E_H264_HD_SVC_EXTENSION_1: u32 = 0xfb48, unordered;
        /// Encoder aspect ratio.
        E_ASPECT_RATIO: u32 = 0xfb4c, unordered;
        /// Encoder extended sample aspect ratio.
        E_EXTENDED_SAR: u32 = 0xfb50, unordered;
        /// Encoder H.264 options.
        E_H264_OPTIONS: u32 = 0xfb54, unordered;
        /// Encoder H.264 options 2.
        E_H264_OPTIONS_2: u32 = 0xfb58, unordered;
        /// Encoder H.264 loop filter alpha offset.
        E_H264_LF_ALPHA_OFFSET: u32 = 0xfb5c, unordered;
        /// Encoder H.264 loop filter beta offset.
        E_H264_LF_BETA_OFFSET: u32 = 0xfb60, unordered;
        /// Encoder H.264 refresh period.
        E_H264_REFRESH_PERIOD: u32 = 0xfb64, unordered;
        /// Encoder H.264 FMO slice grp map type.
        E_H264_FMO_SLICE_GRP_MAP_TYPE: u32 = 0xfb68, unordered;
        /// Encoder H.264 FMO number of slice grp minus1.
        E_H264_FMO_NUM_SLICE_GRP_MINUS1: u32 = 0xfb6c, unordered;
        /// Encoder H.264 FMO slice grp change dir.
        E_H264_FMO_SLICE_GRP_CHANGE_DIR: u32 = 0xfb70, unordered;
        /// Encoder H.264 FMO slice grp change rate minus1.
        E_H264_FMO_SLICE_GRP_CHANGE_RATE_MINUS1: u32 = 0xfb74, unordered;
        /// Flexible macroblock ordering run lengths minus one.
        E_H264_FMO_RUN_LENGTH_MINUS1_0: u32 = 0xfb78, array(4, 4), unordered;
        /// Arbitrary slice order entries.
        E_H264_ASO_SLICE_ORDER_0: u32 = 0xfb88, array(8, 4), unordered;
        /// Encoder H.264 chroma QP offset.
        E_H264_CHROMA_QP_OFFSET: u32 = 0xfba8, unordered;
        /// Encoder number of t layer.
        E_NUM_T_LAYER: u32 = 0xfbac, unordered;
        /// Quantizer by temporal layer.
        E_HIERARCHICAL_QP_LAYER0: u32 = 0xfbb0, array(7, 4), unordered;
        /// Encoder H.264 frame packing SEI information.
        E_H264_FRAME_PACKING_SEI_INFO: u32 = 0xfc4c, unordered;
        /// Encoder H.264 NAL control.
        E_H264_NAL_CONTROL: u32 = 0xfd14, unordered;
        /// Target bit rate by temporal layer.
        E_HIERARCHICAL_BIT_RATE_LAYER0: u32 = 0xfd18, array(7, 4), unordered;
        /// Encoder MVC frame QP view1.
        E_MVC_FRAME_QP_VIEW1: u32 = 0xfd40, unordered;
        /// Encoder MVC rate control frame rate view1.
        E_MVC_RC_FRAME_RATE_VIEW1: u32 = 0xfd44, unordered;
        /// Encoder MVC rate control bit rate view1.
        E_MVC_RC_BIT_RATE_VIEW1: u32 = 0xfd48, unordered;
        /// Encoder MVC rate control qbound view1.
        E_MVC_RC_QBOUND_VIEW1: u32 = 0xfd4c, unordered;
        /// Encoder MVC rate control mode view1.
        E_MVC_RC_MODE_VIEW1: u32 = 0xfd50, unordered;
        /// Encoder MVC inter view prediction on.
        E_MVC_INTER_VIEW_PREDICTION_ON: u32 = 0xfd80, unordered;
        /// Encoder VP9 option.
        E_VP9_OPTION: u32 = 0xfd90, unordered;
        /// Encoder VP9 filter option.
        E_VP9_FILTER_OPTION: u32 = 0xfd94, unordered;
        /// Encoder VP9 golden frame option.
        E_VP9_GOLDEN_FRAME_OPTION: u32 = 0xfd98, unordered;
        /// Encoder VP8 option.
        E_VP8_OPTION: u32 = 0xfdb0, unordered;
        /// Encoder VP8 filter option.
        E_VP8_FILTER_OPTION: u32 = 0xfdb4, unordered;
        /// Encoder VP8 golden frame option.
        E_VP8_GOLDEN_FRAME_OPTION: u32 = 0xfdb8, unordered;
        /// Encoder HEVC options 2.
        E_HEVC_OPTIONS_2: u32 = 0xfdc4, unordered;
        /// Encoder HEVC options.
        E_HEVC_OPTIONS: u32 = 0xfdd4, unordered;
        /// Encoder HEVC refresh period.
        E_HEVC_REFRESH_PERIOD: u32 = 0xfdd8, unordered;
        /// Encoder HEVC chroma QP offset.
        E_HEVC_CHROMA_QP_OFFSET: u32 = 0xfddc, unordered;
        /// Encoder HEVC loop filter beta offset div2.
        E_HEVC_LF_BETA_OFFSET_DIV2: u32 = 0xfde0, unordered;
        /// Encoder HEVC loop filter tc offset div2.
        E_HEVC_LF_TC_OFFSET_DIV2: u32 = 0xfde4, unordered;
        /// Encoder HEVC NAL control.
        E_HEVC_NAL_CONTROL: u32 = 0xfde8, unordered;
        /// Encoder VP8 NAL control.
        E_VP8_NAL_CONTROL: u32 = 0xfdf0, unordered;
        /// Encoder VP9 NAL control.
        E_VP9_NAL_CONTROL: u32 = 0xfdf4, unordered;
        /// Encoder content light level information SEI.
        E_CONTENT_LIGHT_LEVEL_INFO_SEI: u32 = 0xfdf8, unordered;
        /// Encoder mastering display colour volume SEI 0.
        E_MASTERING_DISPLAY_COLOUR_VOLUME_SEI_0: u32 = 0xfdfc, array(6, 4), unordered;
        /// Dynamic HDR metadata submitted with an encoded picture.
        E_ST_2094_40_SEI_0: u32 = 0xfe14, array(30, 4), unordered;
        /// Dynamic HDR metadata reported for a decoded picture.
        D_ST_2094_40_SEI_0: u32 = 0xff00, array(30, 4), unordered;
    }
}

/// Decoder film grain overlaps encoder HDR registers in the context window.
pub const D_FILM_GRAIN_0: hw::Reg<u32> = hw::Reg::new(0xfe00);
/// Decoder supplemental data aliases encoder crop registers.
pub const D_PAYLOAD_DATA_0: hw::Reg<u32> = E_CROPPED_FRAME_WIDTH;
/// Context-window registers cleared during wakeup.
pub const CLEAR_COUNT: usize = 1024;
/// Number of decoder display-picture address slots.
pub const DPB_COUNT: u8 = 64;
/// Maximum motion-vector entries before the SLC control bank.
pub const MV_COUNT: u8 = 56;
/// Number of encoder reference slots.
pub const RECON_COUNT: u8 = 17;

hw::regs! {
    /// MFC-side C2SERV aperture in mfc_core_hw_reg_api.c.
    pub map VOTF {
        /// Ring clock.
        VOTF_CLOCK: u32 = votf::CLOCK.offset, unordered;
        /// Ring enable.
        VOTF_RING: u32 = votf::RING.offset, unordered;
        /// Local IP address.
        VOTF_LOCAL: u32 = votf::LOCAL.offset, unordered;
        /// Select set A.
        VOTF_SELECT: u32 = votf::SELECT.offset, unordered;
        /// Immediate updates.
        VOTF_MODE: u32 = votf::MODE.offset, unordered;
        /// Reader enable.
        VOTF_CHANNEL_ENABLE: u32 = votf::FIRST_READER.reg(votf::rx::ENABLE).offset, unordered;
        /// Lost connection recovery controls.
        VOTF_CHANNEL_RECOVERY: u32 = votf::FIRST_READER.reg(votf::rx::RECOVERY).offset, unordered;
        /// Outstanding token limit.
        VOTF_CHANNEL_LIMIT: u32 = votf::FIRST_READER.reg(votf::rx::LIMIT).offset, unordered;
        /// Enable token cropping.
        VOTF_CHANNEL_CROP: u32 = votf::FIRST_READER.reg(votf::rx::CROP).offset, unordered;
        /// Rows in the first token.
        VOTF_CHANNEL_FIRST: u32 = votf::FIRST_READER.reg(votf::rx::FIRST).offset, unordered;
        /// Rows in each subsequent token.
        VOTF_CHANNEL_TOKEN: u32 = votf::FIRST_READER.reg(votf::rx::LINES).offset, unordered;
        /// Transport rows per frame.
        VOTF_CHANNEL_FRAME: u32 = votf::FIRST_READER.reg(votf::rx::FRAME).offset, unordered;
    }
}

/// Reader stride on the dedicated codec aperture.
pub const VOTF_STRIDE: usize = votf::READ_STRIDE;
hw::regs! {
    /// Hardware flow-control output aperture.
    pub map HWFC {
        /// Job index matched by the transport mux.
        HWFC_INDEX: u32 = 0x000, unordered;
    }
}

hw::regs! {
    /// Optional external AXI attribute window, mfc_slc.c.
    pub map SYSREG {
        /// MFC cache attribute override.
        AX_CACHE: u32 = 0x404, unordered;
    }
}
