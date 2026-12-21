//! Samsung yuvp-v1_1 pixel and DMA registers.
hw::regs! {
    /// Offsets within the YUVP IP.
    pub map YUVP {
        /// Input image dimensions.
        SIZE: u32 = 0x200, unordered;
        /// Live or memory input selector.
        MUX: u32 = 0x210, unordered;
        /// Dither, 4:4:4 and segmentation routing.
        DEMUX: u32 = 0x214, unordered;
        /// Output crop bypass, position and dimensions.
        CROP: u32 = 0x250, array(3,4), unordered;
        /// Second output path to noise reduction.
        AUX_OUTPUT: u32 = 0x1300, unordered;
        /// Additional output debug and backpressure.
        AUX_CONFIG: u32 = 0x1304, unordered;
        /// Additional output horizontal blank interval.
        AUX_INTERVAL: u32 = 0x1310, unordered;
        /// Luma and interleaved chroma inputs.
        READ: u32 = 0x1800, array(2,0x200), unordered;
        /// Segmentation confidence reader.
        SEGMENT: u32 = 0x1c00, unordered;
        /// Dynamic range distribution map readers.
        DRC: u32 = 0x1e00, array(2,0x200), unordered;
        /// Adaptive equalization histogram reader.
        HIST: u32 = 0x2200, unordered;
        /// Luma and interleaved chroma outputs.
        WRITE: u32 = 0x2400, array(2,0x200), unordered;
        /// Pattern bypass.
        DTP_BYPASS: u32 = 0x3000, unordered;
        /// YUV noise reduction bypass.
        NR_BYPASS: u32 = 0x3200, unordered;
        /// Sensor sampling and biquad normalization.
        BIN: u32 = 0x332c, unordered;
        /// Signed distance to the optical center.
        CENTER: u32 = 0x3354, unordered;
        /// Content-aware noise reduction.
        NR_SEG: u32 = 0x3398, unordered;
        /// Dither bypass.
        DITHER_BYPASS: u32 = 0x3c00, unordered;
        /// Adaptive histogram equalization bypass.
        CLAHE_BYPASS: u32 = 0x3d00, unordered;
        /// Full image size and strip geometry.
        CLAHE_SIZE: u32 = 0x3d08, array(3,4), unordered;
        /// Inverse color matrix control.
        INVERSE: u32 = 0x3e00, unordered;
        /// RGB degamma bypass.
        DEGAMMA_BYPASS: u32 = 0x3f00, unordered;
        /// RGB gamma bypass.
        GAMMA_BYPASS: u32 = 0x4200, unordered;
        /// Opto-electronic transfer function bypass.
        OETF_BYPASS: u32 = 0x4500, unordered;
        /// Color matrix bypass.
        CCM_BYPASS: u32 = 0x4800, unordered;
        /// Content-aware color correction.
        CCM_SEG: u32 = 0x483c, unordered;
        /// PRC bypass.
        PRC_BYPASS: u32 = 0x4c00, unordered;
        /// Edge enhancement bypass.
        SHARPEN_BYPASS: u32 = 0x5000, unordered;
        /// Full sensor extent, crop origin, sample step and strip start.
        SHARPEN_SENSOR: u32 = 0x500c, array(4,4), unordered;
        /// Content-aware edge enhancement.
        SHARPEN_SEG: u32 = 0x5200, unordered;
        /// Tone mapping bypass.
        TMC_BYPASS: u32 = 0x5c00, unordered;
        /// Tone-mapping strip start.
        TMC_STRIP: u32 = 0x5c04, unordered;
        /// Dynamic range compression table. Data and trigger per bank.
        TONE_PORT: u32 = 0x5fac, array(4,4), unordered;
        /// Tone RAM bank.
        TONE_SELECT: u32 = 0x5fbc, unordered;
        /// Face tone table. Data and trigger per bank.
        FACE_PORT: u32 = 0x5fc0, array(4,4), unordered;
        /// Distribution bypass.
        DIST_BYPASS: u32 = 0x6000, unordered;
        /// Active distribution grid dimensions.
        GRID: u32 = 0x6108, array(2,4), unordered;
        /// Number of distribution maps.
        GRID_COUNT: u32 = 0x6198, unordered;
        /// Distribution strip start.
        DIST_STRIP: u32 = 0x63c0, unordered;
    }
}
