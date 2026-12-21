//! Samsung rgbp-v1_1 pixel and DMA registers.
hw::regs! {
    /// Offsets within the RGBP IP.
    pub map RGBP {
        /// Source and destination chain dimensions.
        SIZE: u32 = 0x200, array(2,4), unordered;
        /// Luma shading source.
        MUX: u32 = 0x210, unordered;
        /// Demosaic and scaler fan-out.
        DEMUX: u32 = 0x214, unordered;
        /// Saturation flag output gate.
        SATURATION: u32 = 0x218, unordered;
        /// Internal line buffer horizontal blank interval.
        HBLANK: u32 = 0x220, unordered;
        /// Live crop bypass, position and size.
        LIVE_CROP: u32 = 0x230, array(3,4), unordered;
        /// DMA crop control and four position/size pairs.
        DMA_CROP: u32 = 0x250, array(9,4), unordered;
        /// YUV compression path gate.
        SBWC: u32 = 0x294, unordered;
        /// Replacement RGB even and odd readers.
        REPLAY: u32 = 0x1800, array(2,0x200), unordered;
        /// High-frequency decomposed luma writer.
        DETAIL: u32 = 0x2000, unordered;
        /// Saturation flag writer.
        FLAGS: u32 = 0x2200, unordered;
        /// Y and CbCr writeback channels.
        WRITE: u32 = 0x2400, array(2,0x200), unordered;
        /// Replacement RGB even and odd writers.
        REPLACE: u32 = 0x2800, array(2,0x200), unordered;
        /// Digital pattern selection.
        PATTERN: u32 = 0x3000, unordered;
        /// Pattern width and height.
        DTP_SIZE: u32 = 0x302c, array(2,4), unordered;
        /// Pattern Bayer order.
        DTP_ORDER: u32 = 0x3038, unordered;
        /// Bayer noise reduction bypass.
        DNS_BYPASS: u32 = 0x3100, unordered;
        /// Sensor sample step.
        BIN: u32 = 0x31a4, unordered;
        /// Normalized radial scale adjustment.
        SHIFT: u32 = 0x31a8, unordered;
        /// Signed distance to optical center.
        CENTER: u32 = 0x31c0, unordered;
        /// Bayer noise reduction order.
        DNS_ORDER: u32 = 0x31c4, unordered;
        /// Demosaic bypass.
        DEMOSAIC_BYPASS: u32 = 0x3200, unordered;
        /// Demosaic Bayer order.
        DEMOSAIC_ORDER: u32 = 0x3278, unordered;
        /// Tetra-pattern remosaic bypass.
        TETRA_BYPASS: u32 = 0x3300, unordered;
        /// Luma shading bypass.
        SHADING_BYPASS: u32 = 0x3400, unordered;
        /// Lens shading binning and two 20-bit steps.
        SHADING_GRID: u32 = 0x3408, array(3,4), unordered;
        /// Lens shading crop start and signed radial origin.
        SHADING_ORIGIN: u32 = 0x3418, array(3,4), unordered;
        /// Luma shading RAM bank.
        SHADING_SELECT: u32 = 0x3584, unordered;
        /// First grid node.
        SHADING_START: u32 = 0x3588, unordered;
        /// 15-bit luma shading ports for banks A and B.
        SHADING_PORT: u32 = 0x358c, array(2,4), unordered;
        /// RGB gamma bypass.
        GAMMA_BYPASS: u32 = 0x3600, unordered;
        /// Global tone mapping bypass.
        TONE_BYPASS: u32 = 0x3900, unordered;
        /// RGB to YUV bypass.
        COLOR_BYPASS: u32 = 0x3b00, unordered;
        /// Chroma decimation bypass.
        SUBSAMPLE_BYPASS: u32 = 0x3c00, unordered;
        /// Saturation flag bypass.
        SAT_BYPASS: u32 = 0x3d00, unordered;
        /// Saturation detector Bayer order.
        SAT_ORDER: u32 = 0x3d1c, unordered;
        /// High-frequency decomposition bypass.
        DECOMP_BYPASS: u32 = 0x3e00, unordered;
        /// Residual frame dimensions, height first.
        DECOMP_SIZE: u32 = 0x3e08, unordered;
        /// Residual, fine and medium weights.
        WEIGHT: u32 = 0x3e0c, array(3,4), unordered;
        /// Coring threshold one.
        CORING: u32 = 0x3e50, unordered;
        /// Positive and negative gains followed by post gain.
        GAIN: u32 = 0x3e5c, array(7,4), unordered;
        /// Positive and negative limits.
        LIMIT: u32 = 0x3e78, unordered;
        /// Color matrix bypass.
        CCM_BYPASS: u32 = 0x4000, unordered;
        /// Bypass, split and phase controls.
        SCALER: u32 = 0x4400, array(4,4), unordered;
        /// Destination and Q20 horizontal and vertical steps.
        REDUCE: u32 = 0x441c, array(3,4), unordered;
        /// Low-resolution luma gamma bypass.
        LOW_BYPASS: u32 = 0x4600, unordered;
        /// High-resolution luma upscaler gate.
        EXPAND: u32 = 0x4800, unordered;
        /// Reconstruction target and Q20 steps.
        RESTORE: u32 = 0x481c, array(3,4), unordered;
        /// High-resolution luma gamma bypass.
        HIGH_BYPASS: u32 = 0x4a00, unordered;
    }
}
