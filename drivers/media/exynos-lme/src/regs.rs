//! LME 2.1 offsets from `is-sfr-lme-v2_1.h`. The global controls live
//! at 0x8000, after four COREX sets at 0x2000 intervals.
hw::regs! {
    /// Direct controls and the first COREX register set.
    pub map LME {
        /// Inter-frame processing gap.
        GAP: u32 = 0x02c, unordered;
        /// Report input and output protocol corruption.
        CORRUPTION: u32 = 0x09c, unordered;
        /// Cache bypass, prefetch and accounting controls.
        CACHE: u32 = 0x100, unordered;
        /// Cache raster dimensions.
        IMAGE: u32 = 0x104, array(2,0xc), unordered;
        /// Eight-bit luma base addresses.
        INPUT: u32 = 0x108, array(2,0xc), unordered;
        /// Bytes between cache source rows.
        PITCH: u32 = 0x10c, array(2,0xc), unordered;
        /// Cache input crop.
        ORIGIN: u32 = 0x11c, array(2,4), unordered;
        /// Cache input gain and offset.
        PIXEL: u32 = 0x124, array(2,4), unordered;
        /// Temporal mode, first frame and direction controls.
        MV_MODE: u32 = 0x200, unordered;
        /// Motion estimation cost controls.
        METRIC: u32 = 0x204, unordered;
        /// Metric weights and noise level.
        WEIGHT: u32 = 0x208, unordered;
        /// Search limits in pixels.
        SEARCH: u32 = 0x20c, unordered;
        /// Active image dimensions.
        SIZE: u32 = 0x210, unordered;
        /// Motion engine prefetch.
        PREFETCH: u32 = 0x214, unordered;
        /// Read arbitration schedule length.
        READ_LENGTH: u32 = 0x404, unordered;
        /// Write arbitration schedule length.
        WRITE_LENGTH: u32 = 0x408, unordered;
        /// Read arbitration assignments.
        READ_SLOTS: u32 = 0x40c, unordered;
        /// Write arbitration assignments.
        WRITE_SLOTS: u32 = 0x450, array(3,4), unordered;
        /// Address and data FIFO depths.
        WRITE_FIFO: u32 = 0x4b4, array(2,4), unordered;
        /// Write address outstanding limit.
        WRITE_LIMIT: u32 = 0x4c0, unordered;
        /// Cache input DMA enable and origin.
        CACHE_IN: u32 = 0x600, unordered;
        /// Macroblock motion reader enable and origin.
        HISTORY_IN: u32 = 0x700, unordered;
        /// Sub-block motion writer enable and origin.
        MV_OUT: u32 = 0x900, unordered;
        /// Absolute difference writer enable and origin.
        SAD_OUT: u32 = 0xb00, unordered;
        /// Macroblock motion writer enable and origin.
        HISTORY_OUT: u32 = 0xd00, unordered;
        /// Interrupt level selection.
        LEVEL: u32 = 0xf00, unordered;
        /// Enabled events upon shadow transfer.
        MASK: u32 = 0xf08, unordered;
        /// Read and write AXI CRC seeds.
        SEED: u32 = 0x1000, array(2,8), unordered;
        /// Software reset, self-clearing.
        RESET: u32 = 0x8008, unordered;
        /// Pipeline quiescence.
        IDLE: u32 = 0x8020, unordered;
        /// Processing clock request.
        PROCESSING: u32 = 0x803c, unordered;
        /// Queue or sequence mode.
        SCHEDULER: u32 = 0x8048, unordered;
        /// Current COREX bank.
        ACTIVE: u32 = 0x8060, unordered;
        /// Pending configuration count.
        FULLNESS: u32 = 0x8068, unordered;
        /// Publish one shadow set to the frame queue.
        DOORBELL: u32 = 0x8070;
        /// Completed or started frames across sets.
        COUNTER: u32 = 0x8078, unordered;
        /// Major, minor and micro version.
        VERSION: u32 = 0x80ec, unordered;
        /// Security context sequence.
        SEQUENCE: u32 = 0x8300, unordered;
        /// History reader rotation pointer.
        ROTATION_RESET: u32 = 0x8824, unordered;
        /// Unmasked interrupt sources.
        INT_RAW: u32 = 0x8f04, unordered;
        /// Active interrupt enables.
        INT_ENABLE: u32 = 0x8f08, unordered;
        /// Masked events.
        INT_STATUS: u32 = 0x8f0c, unordered;
        /// Write one to clear.
        INT_CLEAR: u32 = 0x8f10, unordered;
        /// Configuration transfer gate.
        COREX_ENABLE: u32 = 0x9100, unordered;
        /// Transfer copy modes.
        UPDATE_TYPE: u32 = 0x910c, array(2,4), unordered;
        /// Hardware or software trigger.
        UPDATE_MODE: u32 = 0x9114, array(2,4), unordered;
        /// Software transfer triggers.
        START: u32 = 0x911c, array(2,4), unordered;
        /// Capture the reset state into the shadow registers.
        COPY: u32 = 0x9124, unordered;
        /// COREX engine busy.
        BUSY: u32 = 0x912c, unordered;
        /// Enable all four shadow banks.
        MULTISET: u32 = 0x9168, unordered;
    }
}

/// Client offsets shared by the image cache and vector ports.
pub mod dma {
    hw::regs! {
        /// Relative DMA client registers.
        pub map CHANNEL {
            /// DMA client enable.
            ENABLE: u32 = 0x000, unordered;
            /// First device address.
            ADDRESS: u32 = 0x004, unordered;
            /// Burst length.
            BURST: u32 = 0x008, unordered;
            /// Bytes per active row.
            ROW: u32 = 0x00c, unordered;
            /// Active row count.
            LINES: u32 = 0x018, unordered;
            /// Row distance.
            STRIDE: u32 = 0x020, unordered;
            /// Hardware-controlled traversal.
            DIRECTION: u32 = 0x028, unordered;
            /// Input formatter bytes per row.
            FORMAT_WIDTH: u32 = 0x034, unordered;
            /// Line, pre, post, pixel and stall gaps.
            GAPS: u32 = 0x048, array(5,4), unordered;
            /// Component packing.
            PACKING: u32 = 0x05c, unordered;
            /// Bit padding and shift.
            PADDING: u32 = 0x060, unordered;
            /// Channel selectors.
            MIX: u32 = 0x068, array(2,4), unordered;
            /// Client flush.
            FLUSH: u32 = 0x078, unordered;
            /// Per-client outstanding transactions.
            OUTSTANDING: u32 = 0x07c, unordered;
            /// Client data FIFO size.
            FIFO_DEPTH: u32 = 0x0bc, unordered;
            /// Burst alignment.
            ALIGN: u32 = 0x0c0, unordered;
            /// Automatic flush at frame boundary.
            SELF_FLUSH: u32 = 0x0c8, unordered;
            /// Second base in a rotation pair.
            SECOND: u32 = 0x100, unordered;
            /// Enabled addresses and rotation size.
            ROTATE: u32 = 0x11c, unordered;
        }
    }
}
/// IP version 2.1.0.
pub const IP: u32 = 0x0201_0000;
/// Byte spacing between shadow sets.
pub const BANK: usize = 0x2000;
/// Start of live registers used by clocks, IRQs and queue control.
pub const DIRECT: usize = 0x8000;
