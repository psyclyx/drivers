//! Top, CAMIF, raw, write bus and processor apertures from
//! `cam_tfe530.h`. Offsets include the leading decoder window.
use crate::Port;
use hw::Reg;
hw::regs! {
    /// Titan Front End 530.
    pub map TFE {
        /// Core revision.
        HW_VERSION: u32 = 0x1000, unordered;
        /// Core capabilities.
        HW_CAPABILITY: u32 = 0x1004, unordered;
        /// Lens processing features.
        LENS_FEATURE: u32 = 0x1008, unordered;
        /// Statistics features.
        STATS_FEATURE: u32 = 0x100c, unordered;
        /// Zoom features.
        ZOOM_FEATURE: u32 = 0x1010, unordered;
        /// Logic and register reset.
        GLOBAL_RESET_CMD: u32 = 0x1014, unordered;
        /// Core clock gating.
        CORE_CGC_CTRL: u32 = 0x1018, unordered;
        /// AHB clock gating.
        AHB_CGC_CTRL: u32 = 0x101c, unordered;
        /// Input selection and dual synchronization.
        CORE_CFG_0: u32 = 0x1024, unordered;
        /// Additional clock control.
        CORE_CFG_1: u32 = 0x1028, unordered;
        /// Commit path register updates.
        REG_UPDATE_CMD: u32 = 0x102c;
        /// Top IRQ commit.
        TOP_IRQ_CMD: u32 = 0x1030, unordered;
        /// Top IRQ masks.
        TOP_IRQ_MASK: u32 = 0x1034, array(3,4), unordered;
        /// Top W1C staging.
        TOP_IRQ_CLEAR: u32 = 0x1040, array(3,4), unordered;
        /// Top IRQ status.
        TOP_IRQ_STATUS: u32 = 0x104c, array(3,4), unordered;
        /// Sensor timing measurement.
        DIAG_CONFIG: u32 = 0x1060, unordered;
        /// Sensor blanking status.
        DIAG_SENSOR_STATUS: u32 = 0x1064, array(2,4), unordered;
        /// Measured frames.
        DIAG_SENSOR_FRAME_CNT_STATUS: u32 = 0x106c, unordered;
        /// Configuration violations.
        VIOLATION_STATUS: u32 = 0x1070, unordered;
        /// Stats throttling.
        STATS_THROTTLE_CNT_CFG: u32 = 0x1074, array(2,4), unordered;
        /// Debug registers.
        DEBUG: u32 = 0x10a0, array(4,4), unordered;
        /// Debug enable.
        DEBUG_CFG: u32 = 0x10dc, unordered;
        /// Performance monitor.
        PERF_CNT_CFG: u32 = 0x10e0, unordered;
        /// Pixel counter.
        PERF_PIXEL_COUNT: u32 = 0x10e4, unordered;
        /// Line counter.
        PERF_LINE_COUNT: u32 = 0x10e8, unordered;
        /// Stall counter.
        PERF_STALL_COUNT: u32 = 0x10ec, unordered;
        /// Always-on counter.
        PERF_ALWAYS_COUNT: u32 = 0x10f0, unordered;
        /// Performance counter state.
        PERF_COUNT_STATUS: u32 = 0x10f4, unordered;
        /// CAMIF and RDI revisions.
        INPUT_HW_VERSION: u32 = 0x1200, array(4,0x200), unordered;
        /// CAMIF and RDI state.
        INPUT_HW_STATUS: u32 = 0x1204, array(4,0x200), unordered;
        /// CAMIF and RDI pixel patterns and enables.
        INPUT_MODULE_CFG: u32 = 0x1260, array(4,0x200), unordered;
        /// PDAF horizontal crop.
        PDAF_RAW_CROP_WIDTH_CFG: u32 = 0x1268, unordered;
        /// PDAF vertical crop.
        PDAF_RAW_CROP_HEIGHT_CFG: u32 = 0x126c, unordered;
        /// PDAF line skip.
        LINE_SKIP_PATTERN: u32 = 0x1270, unordered;
        /// PDAF pixel skip.
        PIXEL_SKIP_PATTERN: u32 = 0x1274, unordered;
        /// Pixel and line periods.
        PERIOD_CFG: u32 = 0x1278, unordered;
        /// Input IRQ subsampling.
        IRQ_SUBSAMPLE_PATTERN: u32 = 0x127c, unordered;
        /// Two CAMIF epoch lines.
        EPOCH_IRQ_CFG: u32 = 0x1280, unordered;
        /// RDI skip periods.
        RDI_SKIP_PERIOD: u32 = 0x1468, array(3,0x200), unordered;
        /// RDI IRQ subsampling.
        RDI_IRQ_SUBSAMPLE_PATTERN: u32 = 0x146c, array(3,0x200), unordered;
        /// RDI epoch lines.
        RDI_EPOCH_IRQ: u32 = 0x1470, array(3,0x200), unordered;
        /// Write bus revision.
        BUS_HW_VERSION: u32 = 0x1a00, unordered;
        /// Bus clock gating override.
        BUS_CGC_OVD: u32 = 0x1a08, unordered;
        /// Dual composite group control.
        BUS_COMP_CFG_0: u32 = 0x1a0c, unordered;
        /// Dual composite group mask.
        BUS_COMP_CFG_1: u32 = 0x1a10, unordered;
        /// Write bus IRQ masks.
        BUS_IRQ_MASK: u32 = 0x1a18, array(2,4), unordered;
        /// Write bus W1C staging.
        BUS_IRQ_CLEAR: u32 = 0x1a20, array(2,4), unordered;
        /// Write bus IRQ status.
        BUS_IRQ_STATUS: u32 = 0x1a28, array(2,4), unordered;
        /// Write bus IRQ commit.
        BUS_IRQ_CMD: u32 = 0x1a30, unordered;
        /// Frame header selection.
        FRAMEHEADER_CFG: u32 = 0x1a34, array(4,4), unordered;
        /// Power isolation.
        PWR_ISO_CFG: u32 = 0x1a5c, unordered;
        /// Clear overflow latches.
        OVERFLOW_STATUS_CLEAR: u32 = 0x1a60, unordered;
        /// CCIF violations.
        CCIF_VIOLATION_STATUS: u32 = 0x1a64, unordered;
        /// Write master overflow latches.
        OVERFLOW_STATUS: u32 = 0x1a68, unordered;
        /// Bad image dimensions.
        IMAGE_SIZE_VIOLATION_STATUS: u32 = 0x1a70, unordered;
        /// Bus performance configuration.
        BUS_PERF_COUNT_CFG: u32 = 0x1a74, array(8,4), unordered;
        /// Bus performance values.
        BUS_PERF_COUNT_VAL: u32 = 0x1a94, array(8,4), unordered;
        /// Bus performance status.
        BUS_PERF_COUNT_STATUS: u32 = 0x1ab4, unordered;
        /// Bus debug control.
        DEBUG_STATUS_TOP_CFG: u32 = 0x1ad4, unordered;
        /// Bus debug status.
        DEBUG_STATUS_TOP: u32 = 0x1ad8, unordered;
        /// Bus test control.
        BUS_TEST_BUS_CTRL: u32 = 0x1adc, unordered;
        /// Enable and frame mode.
        WM_CFG: u32 = 0x1c00, array(10,0x100);
        /// DMA destination.
        WM_IMAGE_ADDR: u32 = 0x1c04, array(10,0x100);
        /// Slice increment in bytes.
        WM_FRAME_INCR: u32 = 0x1c08, array(10,0x100), unordered;
        /// Programmed width and height.
        WM_IMAGE_CFG_0: u32 = 0x1c0c, array(10,0x100), unordered;
        /// Horizontal stripe start.
        WM_IMAGE_CFG_1: u32 = 0x1c10, array(10,0x100), unordered;
        /// Plane stride.
        WM_IMAGE_CFG_2: u32 = 0x1c14, array(10,0x100), unordered;
        /// Output packing.
        WM_PACKER_CFG: u32 = 0x1c18, array(10,0x100), unordered;
        /// Burst limit.
        WM_BW_LIMIT: u32 = 0x1c1c, array(10,0x100), unordered;
        /// Header destination.
        WM_FRAME_HEADER_ADDR: u32 = 0x1c20, array(10,0x100);
        /// Header increment.
        WM_FRAME_HEADER_INCR: u32 = 0x1c24, array(10,0x100), unordered;
        /// Header controls.
        WM_FRAME_HEADER_CFG: u32 = 0x1c28, array(10,0x100), unordered;
        /// Completion IRQ period.
        WM_IRQ_SUBSAMPLE_PERIOD: u32 = 0x1c30, array(10,0x100), unordered;
        /// Completion IRQ pattern.
        WM_IRQ_SUBSAMPLE_PATTERN: u32 = 0x1c34, array(10,0x100), unordered;
        /// Frame skip period.
        WM_FRAMEDROP_PERIOD: u32 = 0x1c38, array(10,0x100), unordered;
        /// Frame acceptance pattern.
        WM_FRAMEDROP_PATTERN: u32 = 0x1c3c, array(10,0x100), unordered;
        /// Last consumed address.
        WM_ADDR_STATUS_0: u32 = 0x1c68, array(10,0x100), unordered;
        /// Address status one.
        WM_ADDR_STATUS_1: u32 = 0x1c6c, array(10,0x100), unordered;
        /// Address status two.
        WM_ADDR_STATUS_2: u32 = 0x1c70, array(10,0x100), unordered;
        /// Address status three.
        WM_ADDR_STATUS_3: u32 = 0x1c74, array(10,0x100), unordered;
        /// Debug selection.
        WM_DEBUG_STATUS_CFG: u32 = 0x1c78, array(10,0x100), unordered;
        /// Debug status zero.
        WM_DEBUG_STATUS_0: u32 = 0x1c7c, array(10,0x100), unordered;
        /// Debug status one.
        WM_DEBUG_STATUS_1: u32 = 0x1c80, array(10,0x100), unordered;
        /// Image processing and statistics status.
        CLC_STATUS: u32 = 0x2604, array(10,0x200), unordered;
        /// Channel gain configuration words.
        IQ_CHANNEL_GAIN: u32 = 0x2660, array(14,4), unordered;
        /// Lens shading configuration words.
        IQ_LENS_ROLL_OFF: u32 = 0x2860, array(10,4), unordered;
        /// White balance and Bayer downsampling configuration words.
        IQ_WB_BDS: u32 = 0x2a60, array(54,4), unordered;
        /// Histogram configuration words.
        IQ_BHIST: u32 = 0x2c60, array(9,4), unordered;
        /// Tintless Bayer grid configuration words.
        IQ_TINTLESS_BG: u32 = 0x2e60, array(8,4), unordered;
        /// Bayer autofocus configuration words.
        IQ_BAF: u32 = 0x3060, array(45,4), unordered;
        /// White balance grid configuration words.
        IQ_AWB_BG: u32 = 0x3260, array(7,4), unordered;
        /// Exposure grid configuration words.
        IQ_AEC_BG: u32 = 0x3460, array(7,4), unordered;
        /// Raw output configuration words.
        IQ_RAW_OUT: u32 = 0x3660, array(10,4), unordered;
        /// Post-downsampling crop configuration words.
        IQ_CROP_POST_BDS: u32 = 0x3860, array(10,4), unordered;
    }
}

impl Port {
    /// Register within this output's write master.
    #[must_use]
    #[inline]
    pub const fn reg(self, first: Reg<u32>) -> Reg<u32> {
        first.at(self.wm(), 0x100)
    }
}
