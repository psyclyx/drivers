//! GDC local registers. The common registers and channel-relative
//! offsets are defined by `pablo_cmdq`.
hw::regs! {
    /// YUV correction and surface registers.
    pub map GDC {
        /// C-loader reader gate.
        LOADER_RDMA: u32 = 0x1600, unordered;
        /// Luma reader enable and channel origin.
        READ_Y: u32 = 0x1800, unordered;
        /// Chroma reader enable and channel origin.
        READ_UV: u32 = 0x1a00, unordered;
        /// Writer enable and channel origin.
        WRITE: u32 = 0x1c00, unordered;
        /// Input sampling, component packing, mono and bypass.
        YUV_FORMAT: u32 = 0x1e00, unordered;
        /// Decompressor and compressor modes.
        COMPRESSOR: u32 = 0x1e04, unordered;
        /// Horizontal and vertical mirror settings.
        CONFIG: u32 = 0x1e08, unordered;
        /// Boundary interpolation control.
        BOUNDARY_OPTION: u32 = 0x1e0c, unordered;
        /// Grid coordinate reference.
        GRID_MODE: u32 = 0x1e10, unordered;
        /// Full input dimensions.
        INPUT_ORG_SIZE: u32 = 0x1e14, unordered;
        /// Source crop size.
        INPUT_CROP_SIZE: u32 = 0x1e18, unordered;
        /// Source crop top left.
        INPUT_CROP_START: u32 = 0x1e1c, unordered;
        /// Active destination size.
        OUT_CROP_SIZE: u32 = 0x1e20, unordered;
        /// Centered destination crop.
        OUT_CROP_START: u32 = 0x1e24, unordered;
        /// Displacement grid multipliers.
        SCALE: u32 = 0x1e30, unordered;
        /// Extra fractional bits on each axis.
        SCALE_SHIFTER: u32 = 0x1e34, unordered;
        /// Inverse normalization.
        INV_SCALE: u32 = 0x1e38, unordered;
        /// Output step in Q13.
        OUT_SCALE: u32 = 0x1e40, unordered;
        /// Interpolation and clamp type.
        INTERPOLATION: u32 = 0x1e44, unordered;
        /// Datapath activity.
        BUSY: u32 = 0x1e48, unordered;
        /// Luma limits.
        LUMA_MINMAX: u32 = 0x1e4c, unordered;
        /// Chroma limits.
        CHROMA_MINMAX: u32 = 0x1e50, unordered;
        /// Output port and tile size on 11.x.
        OUTPUT_SELECT: u32 = 0x1e54, unordered;
        /// Horizontal signed displacement grid.
        GRID_DX: u32 = 0x2000, array(1089,4), unordered;
        /// Vertical signed displacement grid.
        GRID_DY: u32 = 0x3200, array(1089,4), unordered;
    }
}

/// Enough C-loader arena bytes for any one GDC frame.
/// 138 grid packets and at most 22 packets of register pairs.
pub const LOADER_BYTES: usize = 160 * (pablo_cmdq::wire::HEADER + pablo_cmdq::wire::PAYLOAD);
