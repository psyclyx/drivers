//! CAL 9865 display channel windows. RDMA, WDMA and RCD share
//! offsets for the basic DMA registers. See regs-dpp.h and regs-hdr.h.
hw::regs! {
    /// Read, writeback and corner-mask DMA.
    pub map DMA {
        /// Enable, assigned outstanding operations, reset and busy.
        RDMA_ENABLE: u32 = 0x000, unordered;
        /// Status in upper half (W1C), masking and enable in lower half.
        RDMA_IRQ: u32 = 0x004, unordered;
        /// WDMA_OUT_CTRL_0 on output channels.
        RDMA_IN_CTRL_0: u32 = 0x008, unordered;
        /// Uncropped width or WDMA_DST_WIDTH.
        RDMA_SRC_WIDTH: u32 = 0x010, unordered;
        /// Uncropped height or WDMA_DST_HEIGHT.
        RDMA_SRC_HEIGHT: u32 = 0x014, unordered;
        /// Top and left of crop.
        RDMA_SRC_OFFSET: u32 = 0x018, unordered;
        /// Cropped dimensions.
        RDMA_IMG_SIZE: u32 = 0x01c, unordered;
        /// Occluded area origin.
        RDMA_BLOCK_OFFSET: u32 = 0x020, unordered;
        /// Occluded area dimensions.
        RDMA_BLOCK_SIZE: u32 = 0x024, unordered;
        /// Mask fill.
        RCD_BLOCK_VALUE: u32 = 0x028, unordered;
        /// Plane base addresses.
        RDMA_BASEADDR_P0: u32 = 0x040, array(4, 4), unordered;
        /// Per-plane row strides.
        RDMA_SRC_STRIDE_0: u32 = 0x050, array(4, 4), unordered;
        /// Bytes per compressed block.
        RDMA_SBWC_PARAM: u32 = 0x064, unordered;
        /// AFBC block dimensions.
        RDMA_AFBC_PARAM: u32 = 0x070, unordered;
        /// Fetch retry interval.
        RDMA_RECOVERY_CTRL: u32 = 0x080, unordered;
        /// Deadlock detection interval.
        RDMA_DEADLOCK_CTRL: u32 = 0x100, unordered;
        /// Bus service classes zero through seven.
        RDMA_QOS_LUT_LOW: u32 = 0x130, unordered;
        /// Bus service classes eight through fifteen.
        RDMA_QOS_LUT_HIGH: u32 = 0x134, unordered;
        /// Clock gates.
        RDMA_DYNAMIC_GATING_EN: u32 = 0x140, unordered;
        /// Channel protection.
        RDMA_MST_SECURITY: u32 = 0x200, unordered;
        /// DMA fault detail.
        RDMA_CONFIG_ERR_STATUS: u32 = 0x740, unordered;
    }
}
hw::regs! {
    /// Display preprocessor.
    pub map DPP {
        /// IP revision.
        DPP_COM_VERSION: u32 = 0x000, unordered;
        /// Software reset.
        DPP_COM_SWRST_CON: u32 = 0x004, unordered;
        /// IRQ enable.
        DPP_COM_IRQ_CON: u32 = 0x010, unordered;
        /// IRQ masking.
        DPP_COM_IRQ_MASK: u32 = 0x014, unordered;
        /// IRQ status W1C.
        DPP_COM_IRQ_STATUS: u32 = 0x018, unordered;
        /// Illegal configuration fields.
        DPP_COM_CFG_ERROR_STATUS: u32 = 0x01c, unordered;
        /// Alpha, component precision and pixel type.
        DPP_COM_IO_CON: u32 = 0x038, unordered;
        /// Size after rotation.
        DPP_COM_IMG_SIZE: u32 = 0x03c, unordered;
        /// Matrix and color range.
        DPP_COM_CSC_CON: u32 = 0x040, unordered;
        /// Packed signed 7.9 matrix.
        DPP_COM_CSC_COEF0: u32 = 0x044, array(5, 4), unordered;
        /// Chroma offset.
        DPP_COM_SUB_CON: u32 = 0x060, unordered;
        /// Filter bank and scaler enable.
        DPP_COM_SCL_CTRL: u32 = 0x080, unordered;
        /// Scaled dimensions.
        DPP_COM_SCL_SCALED_IMG_SIZE: u32 = 0x084, unordered;
        /// Horizontal step.
        DPP_COM_SCL_H_RATIO: u32 = 0x088, unordered;
        /// Vertical step.
        DPP_COM_SCL_V_RATIO: u32 = 0x08c, unordered;
        /// Horizontal phase.
        DPP_COM_SCL_HPOSITION: u32 = 0x090, unordered;
        /// Vertical phase.
        DPP_COM_SCL_VPOSITION: u32 = 0x094, unordered;
    }
}
hw::regs! {
    /// Polyphase filter bank, repeated every 4096 bytes.
    pub map COEFFICIENTS {
        /// Four taps of nine phases.
        DPP_V_COEF: u32 = 0x000, array(36, 4), unordered;
        /// Eight taps of nine phases.
        DPP_H_COEF: u32 = 0x090, array(72, 4), unordered;
    }
}
hw::regs! {
    /// Line memory controller.
    pub map SRAMC {
        /// Scaler, rotation, compression and pixel type.
        SRAMC_L_COM_MODE_REG: u32 = 0x010, unordered;
        /// First and last destination scanlines.
        SRAMC_L_COM_DST_POSITION_REG: u32 = 0x014, unordered;
    }
}
hw::regs! {
    /// HDR interface.
    pub map HDR_COMMON {
        /// Precision and pixel format.
        LSI_COMM_IO_CON: u32 = 0x00c, unordered;
        /// Post-scale dimensions.
        LSI_COMM_SIZE: u32 = 0x020, unordered;
    }
}
hw::regs! {
    /// HDR v2.2 color pipeline.
    pub map HDR {
        /// Stage enables.
        HDR_HDR_CON: u32 = 0x000, unordered;
        /// Linearization multiplier.
        HDR_EOTF_SCALER: u32 = 0x004, unordered;
        /// EOTF input pairs.
        HDR_EOTF_LUT_TS: u32 = 0x010, array(20, 4), unordered;
        /// EOTF output pairs.
        HDR_EOTF_LUT_VS: u32 = 0x060, array(20, 4), unordered;
        /// Gamut matrix.
        HDR_GM_COEFF: u32 = 0x0b0, array(9, 4), unordered;
        /// Gamut offsets.
        HDR_GM_OFF: u32 = 0x0d4, array(3, 4), unordered;
        /// Tone-mapping luma coefficients.
        HDR_TM_COEFF00: u32 = 0x0e0, array(3, 4), unordered;
        /// Y-mix threshold, value, slope and delta.
        HDR_TM_YMIX_TF: u32 = 0x0ec, array(4, 4), unordered;
        /// Tone-mapping input pairs.
        HDR_TM_LUT_TS: u32 = 0x0fc, array(24, 4), unordered;
        /// Tone-mapping output pairs.
        HDR_TM_LUT_VS: u32 = 0x15c, array(24, 4), unordered;
        /// OETF input pairs.
        HDR_OETF_LUT_TS: u32 = 0x1bc, array(24, 4), unordered;
        /// OETF output pairs.
        HDR_OETF_LUT_VS: u32 = 0x21c, array(24, 4), unordered;
    }
}
/// DMA deadlock.
pub const IDMA_DEADLOCK_IRQ: u32 = 1 << 17;
/// Latched frame completion.
pub const IDMA_FRAME_DONE_IRQ: u32 = 1 << 16;
/// Immediate stop acknowledged.
pub const IDMA_INST_OFF_DONE: u32 = 1 << 20;
/// Compression recovery triggered.
pub const IDMA_RECOVERY_TRG_IRQ: u32 = 1 << 22;
/// Read DMA interrupts.
pub const IDMA_ALL_IRQ_CLEAR: u32 = 0x0dfb_0000;
/// Write DMA interrupts.
pub const ODMA_ALL_IRQ_CLEAR: u32 = 0x101b_0000;
/// Mask DMA interrupts.
pub const RCD_ALL_IRQ_CLEAR: u32 = 0x007b_0000;
/// Illegal core configuration.
pub const DPP_CFG_ERROR_IRQ: u32 = 2;
/// DMA reset.
pub const IDMA_SRESET: u32 = 1 << 8;
/// Transaction in progress.
pub const IDMA_OP_STATUS: u32 = 1 << 2;
/// Copy corner settings into active registers.
pub const IDMA_SFR_UPDATE_FORCE: u32 = 1 << 4;
/// Decode Arm compression.
pub const IDMA_AFBC_EN: u32 = 8;
/// Samsung block compression.
pub const IDMA_SBWC_EN: u32 = 4;
/// Lossy Samsung compression.
pub const IDMA_SBWC_LOSSY: u32 = 1 << 14;
/// Skip occluded rectangle.
pub const IDMA_BLOCK_EN: u32 = 1;
