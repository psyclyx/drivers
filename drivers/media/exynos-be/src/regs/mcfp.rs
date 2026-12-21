//! Samsung mcfp-v10_1 pixel and DMA registers.
hw::regs! {
    /// Offsets within the MCFP IP.
    pub map MCFP {
        /// Current image and saturation map selectors.
        LIVE: u32 = 0x200, unordered;
        /// Current image width and height.
        SIZE: u32 = 0x204, array(2,4), unordered;
        /// Compression component ordering.
        FIRST: u32 = 0x220, unordered;
        /// Select saturation flags on the shared motion channel.
        SHARE: u32 = 0x240, unordered;
        /// Read and write image and weight shift controls.
        SHIFT_IN: u32 = 0x250, array(8,4), unordered;
        /// Feedback from the YUVP noise-reduction stage.
        NR: u32 = 0x28c, unordered;
        /// Noise-reduction input FIFO enable.
        NR_INPUT: u32 = 0x1100, unordered;
        /// Noise-reduction input FIFO configuration.
        NR_CONFIG: u32 = 0x1104, unordered;
        /// Noise-reduction vertical and horizontal blanking.
        NR_BLANK: u32 = 0x110c, array(2,4), unordered;
        /// Current image readers.
        READ: u32 = 0x2000, array(2,0x200), unordered;
        /// Motion vector reader.
        MOTION: u32 = 0x2600, unordered;
        /// Saturation map reader.
        SATURATION: u32 = 0x2800, unordered;
        /// Current and previous dynamic range control readers.
        DRC: u32 = 0x2a00, array(2,0x200), unordered;
        /// Shared history image readers.
        PREVIOUS: u32 = 0x3200, array(4,0x200), unordered;
        /// History weight reader.
        WEIGHTS: u32 = 0x3a00, unordered;
        /// Updated history image writers.
        WRITE: u32 = 0x4000, array(2,0x200), unordered;
        /// Updated history weight writer.
        UPDATE: u32 = 0x4400, unordered;
        /// Geometry matching enable, bypass and motion-vector mode.
        GEOMATCH: u32 = 0x5000, array(3,4), unordered;
        /// Temporal weights from the previous frame.
        WEIGHT_ENABLE: u32 = 0x5010, unordered;
        /// Reference, search, motion grid and fraction.
        GEOMETRY: u32 = 0x5020, array(11,4), unordered;
        /// Motion vector register override.
        VECTORS: u32 = 0x5060, unordered;
        /// Mixer enable and still mode.
        MIXER: u32 = 0x5800, array(2,4), unordered;
        /// Mixer mode.
        MODE: u32 = 0x583c, unordered;
        /// Sensor width and height.
        SENSOR: u32 = 0x5840, array(2,4), unordered;
        /// Motion vector horizontal and vertical scale.
        SCALE: u32 = 0x5c30, array(2,4), unordered;
        /// Fusion ROI start and dimensions.
        FUSION: u32 = 0x5d80, array(2,4), unordered;
        /// Stitch ROI start and dimensions.
        STITCH: u32 = 0x5d9c, array(2,4), unordered;
        /// Sensor binning factors.
        BIN: u32 = 0x5db0, unordered;
        /// Biquad scale shift adder.
        SHIFT: u32 = 0x5db4, unordered;
        /// Sensor center relative to the frame.
        CENTER: u32 = 0x5dbc, unordered;
        /// Live image and weight crop bypass.
        LIVE_BYPASS: u32 = 0x6000, array(2,0x10), unordered;
        /// History image and weight crop bypass.
        DMA_BYPASS: u32 = 0x6030, array(2,0x10), unordered;
        /// Chroma upsampling bypass.
        EXPAND: u32 = 0x6100, unordered;
        /// YUV to RGB bypass.
        COLOR: u32 = 0x6200, unordered;
        /// Gamma correction bypass.
        GAMMA: u32 = 0x6300, unordered;
        /// RGB to YUV bypass.
        INVERSE: u32 = 0x6700, unordered;
        /// Chroma downsampling bypass.
        REDUCE: u32 = 0x6800, unordered;
    }
}
