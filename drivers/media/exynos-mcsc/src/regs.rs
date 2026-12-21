//! Samsung 11.0 register layout, separate from the shared command engine.
//! Channel-relative registers are defined in [pablo_cmdq::dma].
hw::regs! {
    /// Image processing and writeback registers.
    pub map MCSC {
        /// Width of the incoming raster.
        IN_WIDTH: u32 = 0x210, unordered;
        /// Height of the incoming raster.
        IN_HEIGHT: u32 = 0x214, unordered;
        /// Frame rate optimization for multiple buffers.
        FRO: u32 = 0x240, unordered;
        /// Input is luma only.
        MONO: u32 = 0x244, unordered;
        /// Ingress enable.
        FIFO: u32 = 0x1000, unordered;
        /// Stall behavior and built-in data source.
        FIFO_CONFIG: u32 = 0x1004, unordered;
        /// Input horizontal blanking.
        FIFO_INTERVALS: u32 = 0x1010, unordered;
        /// C-loader DMA gate.
        LOADER_RDMA: u32 = 0x1600, unordered;
        /// High-frequency reader gate.
        HF: u32 = 0x1800, unordered;
        /// Write DMA gates and channel origins.
        WRITE: u32 = 0x2000, array(5,0x200), unordered;
        /// Writeback mirror controls.
        FLIP: u32 = 0x21f8, array(5,0x200), unordered;
        /// Constant RGB alpha.
        ALPHA: u32 = 0x21fc, array(5,0x200), unordered;
        /// Luma and chroma dithering or RGB rounding.
        DITHER: u32 = 0x2f00, array(5,0x20), unordered;
        /// Write enable mask indexed by FRO slot.
        SUB_FRAME: u32 = 0x2f08, array(5,0x20), unordered;
        /// Shared SBWC row store start.
        SRAM: u32 = 0x2f10, array(2,0x20), unordered;
        /// Y offset for RGB conversion.
        RGB_OFFSET: u32 = 0x2fc0, unordered;
        /// Shared RGB matrix.
        RGB_COEFFICIENT: u32 = 0x2fc4, array(5,4), unordered;
        /// De-jagging controls.
        DJAG: u32 = 0x4000, unordered;
        /// De-jagging block input size.
        DJAG_SIZE: u32 = 0x4004, unordered;
        /// Prescale source, destination, ratios, phases and rounding.
        DJAG_PS: u32 = 0x4008, array(8,4), unordered;
        /// Recomposition input and crop enables.
        RECOM_CTRL: u32 = 0x4080, unordered;
        /// Detail weight, input dimensions, crop position and size.
        RECOM_WEIGHT: u32 = 0x4088, array(4,4), unordered;
        /// Radial correction. Leave disabled without lens calibration.
        RECOM_RADIAL: u32 = 0x40a4, array(7,4), unordered;
        /// Pre-filter input size.
        PREFILTER_SIZE: u32 = 0x4304, unordered;
        /// Scaler control.
        POLY_CTRL: u32 = 0x5000, array(5,0x100), unordered;
        /// Source offset.
        POLY_POS: u32 = 0x5004, array(5,0x100), unordered;
        /// Source extent.
        POLY_SRC: u32 = 0x5008, array(5,0x100), unordered;
        /// Destination extent.
        POLY_DST: u32 = 0x500c, array(5,0x100), unordered;
        /// Horizontal scale step.
        POLY_H: u32 = 0x5010, array(5,0x100), unordered;
        /// Vertical scale step.
        POLY_V: u32 = 0x5014, array(5,0x100), unordered;
        /// Horizontal initial phase.
        POLY_PHASE_H: u32 = 0x5018, array(5,0x100), unordered;
        /// Vertical initial phase.
        POLY_PHASE_V: u32 = 0x501c, array(5,0x100), unordered;
        /// Rounding mode.
        POLY_ROUND: u32 = 0x5020, array(5,0x100), unordered;
        /// Vertical luma filter banks.
        POLY_Y_V: u32 = 0x5024, array(5,0x100), unordered;
        /// Horizontal luma filter banks.
        POLY_Y_H: u32 = 0x506c, array(5,0x100), unordered;
        /// Vertical chroma filter banks.
        POLY_C_V: u32 = 0x5524, array(5,0x100), unordered;
        /// Horizontal chroma filter banks.
        POLY_C_H: u32 = 0x556c, array(5,0x100), unordered;
        /// Scaler control.
        POST_CTRL: u32 = 0x6000, array(3,0x100), unordered;
        /// Source extent.
        POST_SRC: u32 = 0x6004, array(3,0x100), unordered;
        /// Destination extent.
        POST_DST: u32 = 0x6008, array(3,0x100), unordered;
        /// Horizontal scale step.
        POST_H: u32 = 0x600c, array(3,0x100), unordered;
        /// Vertical scale step.
        POST_V: u32 = 0x6010, array(3,0x100), unordered;
        /// Horizontal initial phase.
        POST_PHASE_H: u32 = 0x6014, array(3,0x100), unordered;
        /// Vertical initial phase.
        POST_PHASE_V: u32 = 0x6018, array(3,0x100), unordered;
        /// Rounding mode.
        POST_ROUND: u32 = 0x601c, array(3,0x100), unordered;
        /// Chroma downsampling.
        CONV420: u32 = 0x6040, array(5,0x100), unordered;
        /// Color adjustment enable.
        BCHS: u32 = 0x6048, array(5,0x100), unordered;
        /// Brightness and contrast.
        LUMA: u32 = 0x604c, array(5,0x100), unordered;
        /// First chroma matrix row.
        CB: u32 = 0x6050, array(5,0x100), unordered;
        /// Second chroma matrix row.
        CR: u32 = 0x6054, array(5,0x100), unordered;
        /// Luma clipping.
        CLIP_Y: u32 = 0x6058, array(5,0x100), unordered;
        /// Chroma clipping.
        CLIP_C: u32 = 0x605c, array(5,0x100), unordered;
        /// Vertical luma filter banks.
        POST_Y_V: u32 = 0x6524, array(3,0x100), unordered;
        /// Horizontal luma filter banks.
        POST_Y_H: u32 = 0x656c, array(3,0x100), unordered;
        /// Vertical chroma filter banks.
        POST_C_V: u32 = 0x6a24, array(3,0x100), unordered;
        /// Horizontal chroma filter banks.
        POST_C_H: u32 = 0x6a6c, array(3,0x100), unordered;
        /// Flow control regions in use.
        FLOW_MODE: u32 = 0x7004, unordered;
        /// Format and DMA IDs for region A or B.
        FLOW_CONFIG: u32 = 0x7014, array(2,0x1c), unordered;
        /// Active image bytes in each plane.
        FLOW_TOTAL: u32 = 0x7018, array(2,0x1c), unordered;
        /// Active scanline bytes in each plane.
        FLOW_WIDTH: u32 = 0x701c, array(2,0x1c), unordered;
        /// Flow control frame start source.
        FLOW_START: u32 = 0x704c, unordered;
        /// Reset circular buffer indexing.
        FLOW_RESET: u32 = 0x7050, unordered;
        /// Port mapping.
        FLOW_MASTER: u32 = 0x705c, unordered;
        /// Region heights in lines.
        FLOW_HEIGHT: u32 = 0x7060, unordered;
    }
}

/// Hardware ID for IP version 11.0.0.
pub const VERSION: u32 = 0x1100_0000;
/// Conservative C-loader arena for five outputs and all eight frame slots.
/// The exact requirement can be obtained from [crate::Job::loader_bytes].
pub const LOADER_BYTES: usize = 256 * (pablo_cmdq::wire::HEADER + pablo_cmdq::wire::PAYLOAD);
