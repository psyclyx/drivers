//! OPE 1.0 and 1.1. All offsets are relative to the embedded dispatcher.
//! Linux `ope_hw_100.h` and `cam_ope_init_hw_version` in `ope_dev.c`.

/// OPE 1.0.
pub const V100: u32 = 0x1000_0000;
/// OPE 1.1.
pub const V110: u32 = 0x1001_0000;
/// Version of the paired input bus.
pub const READ_VERSION: u32 = 0x0005_0000;
/// Version of the paired output bus.
pub const WRITE_VERSION: u32 = 0x2001_0000;

hw::regs! {
    /// TOP, PP, BUS_RD and BUS_WR.
    pub map OPE {
        /// Version.
        TOP_VERSION: u32 = 0x400, unordered;
        /// Software and hardware reset.
        TOP_RESET: u32 = 0x404, unordered;
        /// Core clock gating.
        TOP_CLK: u32 = 0x408, unordered;
        /// AHB clock gating override.
        TOP_CGC: u32 = 0x40c, unordered;
        /// Core configuration.
        TOP_CORE: u32 = 0x410, unordered;
        /// Interrupt status.
        TOP_STATUS: u32 = 0x414, unordered;
        /// Interrupt mask.
        TOP_MASK: u32 = 0x418, unordered;
        /// Clear selected interrupts.
        TOP_CLEAR: u32 = 0x41c, unordered;
        /// Inject selected interrupts.
        TOP_SET: u32 = 0x420, unordered;
        /// Commit interrupt update.
        TOP_CMD: u32 = 0x424, unordered;
        /// Violation flags.
        TOP_VIOLATION: u32 = 0x428, unordered;
        /// Throttle counters.
        TOP_THROTTLE: u32 = 0x42c, unordered;
        /// Debug state 0 through 7.
        TOP_DEBUG: u32 = 0x4a0, array(8,4), unordered;
        /// Debug state 8 and 9.
        TOP_DEBUG_END: u32 = 0x4d0, array(2,4), unordered;
        /// Debug enable.
        TOP_DEBUG_CFG: u32 = 0x4dc, unordered;
        /// Scratch register.
        TOP_SCRATCH: u32 = 0x5f0, unordered;
        /// Image processor blocks including status and tuning registers.
        PP_BANK: u32 = 0x800, array(4352,4), unordered;
        /// Read bus version.
        RD_VERSION: u32 = 0x4c00, unordered;
        /// Read bus software reset.
        RD_RESET: u32 = 0x4c04, unordered;
        /// Read clock gating override.
        RD_CGC: u32 = 0x4c08, unordered;
        /// Read interrupt mask.
        RD_MASK: u32 = 0x4c0c, unordered;
        /// Clear selected read interrupts.
        RD_CLEAR: u32 = 0x4c10, unordered;
        /// Commit read interrupt update.
        RD_CMD: u32 = 0x4c14, unordered;
        /// Read interrupt status.
        RD_STATUS: u32 = 0x4c18, unordered;
        /// Submit a stripe to the input interface.
        RD_GO: u32 = 0x4c1c;
        /// Inject read interrupts.
        RD_SET: u32 = 0x4c20, unordered;
        /// Read signature reset.
        RD_MISR_RESET: u32 = 0x4c24, unordered;
        /// Security configuration.
        RD_SECURITY: u32 = 0x4c28, unordered;
        /// Read isolation configuration.
        RD_ISO: u32 = 0x4c2c, unordered;
        /// Read isolation seed.
        RD_ISO_SEED: u32 = 0x4c30, unordered;
        /// Read master enable.
        RM_CORE: u32 = 0x4c50, array(2,0xa0), unordered;
        /// Stripe position and input pixel pattern.
        RM_META: u32 = 0x4c54, array(2,0xa0), unordered;
        /// Device-visible source address.
        RM_ADDRESS: u32 = 0x4c58, array(2,0xa0);
        /// Input width and height.
        RM_SIZE: u32 = 0x4c5c, array(2,0xa0), unordered;
        /// Read stride in bytes.
        RM_STRIDE: u32 = 0x4c60, array(2,0xa0), unordered;
        /// Unpack mode and alignment.
        RM_UNPACK: u32 = 0x4c64, array(2,0xa0), unordered;
        /// Latency buffer allocation.
        RM_LATENCY: u32 = 0x4c78, array(2,0xa0), unordered;
        /// Read signature configuration 0.
        RM_MISR0: u32 = 0x4c80, array(2,0xa0), unordered;
        /// Read signature configuration 1.
        RM_MISR1: u32 = 0x4c84, array(2,0xa0), unordered;
        /// Read signature.
        RM_MISR: u32 = 0x4c88, array(2,0xa0), unordered;
        /// Write bus version.
        WR_VERSION: u32 = 0x4d90, unordered;
        /// Write clock gating override.
        WR_CGC: u32 = 0x4d98, unordered;
        /// Write interrupt masks.
        WR_MASK: u32 = 0x4da8, array(2,4), unordered;
        /// Write interrupt clears.
        WR_CLEAR: u32 = 0x4db0, array(2,4), unordered;
        /// Write interrupt status.
        WR_STATUS: u32 = 0x4db8, array(2,4), unordered;
        /// Commit write interrupt update.
        WR_CMD: u32 = 0x4dc0, unordered;
        /// Global frame header configuration.
        WR_HEADER: u32 = 0x4dc4, unordered;
        /// Local frame header configuration.
        WR_LOCAL: u32 = 0x4ddc, unordered;
        /// Inject write interrupts.
        WR_SET: u32 = 0x4de0, array(2,4), unordered;
        /// Write isolation configuration.
        WR_ISO: u32 = 0x4dec, unordered;
        /// Bus violation flags.
        WR_VIOLATION: u32 = 0x4df4, unordered;
        /// Image size violation flags.
        WR_SIZE_VIOLATION: u32 = 0x4e00, unordered;
        /// Write signature configuration 0.
        WR_MISR0: u32 = 0x4e48, unordered;
        /// Write signature configuration 1.
        WR_MISR1: u32 = 0x4e4c, unordered;
        /// Write signature read selector.
        WR_MISR_SEL: u32 = 0x4e58, unordered;
        /// Write signature reset.
        WR_MISR_RESET: u32 = 0x4e5c, unordered;
        /// Write signature.
        WR_MISR: u32 = 0x4e60, unordered;
        /// Write master enable.
        WM_CORE: u32 = 0x4f90, array(8,0x100), unordered;
        /// Device-visible destination address.
        WM_ADDRESS: u32 = 0x4f94, array(8,0x100);
        /// Output height and width.
        WM_SIZE: u32 = 0x4f9c, array(8,0x100), unordered;
        /// Horizontal displacement.
        WM_X_INIT: u32 = 0x4fa0, array(8,0x100), unordered;
        /// Write stride in bytes.
        WM_STRIDE: u32 = 0x4fa4, array(8,0x100), unordered;
        /// Pack mode and alignment.
        WM_PACK: u32 = 0x4fa8, array(8,0x100), unordered;
        /// Write bandwidth limit.
        WM_LIMIT: u32 = 0x4fac, array(8,0x100), unordered;
        /// Frame header address.
        WM_HEADER: u32 = 0x4fb0, array(8,0x100), unordered;
        /// Completion subsample period.
        WM_PERIOD: u32 = 0x4fc0, array(8,0x100), unordered;
        /// Completion subsample pattern.
        WM_PATTERN: u32 = 0x4fc4, array(8,0x100), unordered;
    }
}
