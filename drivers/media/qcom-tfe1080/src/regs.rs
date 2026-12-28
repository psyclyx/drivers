//! Registers from `cam_tfe1080.h` and `cam_vfe_lite108x.h`. The bus block
//! sits at 0x1000 in the full front end and at 0x9800 in the lite one, the
//! top block at 0 and 0x9000.

hw::regs! {
    /// Bus block, relative to [`crate::wire::Variant::bus`].
    pub map TFE1080_BUS {
        /// Bus revision.
        BUS_VERSION: u32 = 0x000, unordered;
        /// Error enable; the second word enables early-done.
        BUS_MASK: u32 = 0x018, array(2, 4), unordered;
        /// Error acknowledgement.
        BUS_CLEAR: u32 = 0x020, array(2, 4), unordered;
        /// Error status.
        BUS_STATUS: u32 = 0x028, array(2, 4), unordered;
        /// Applies staged acknowledgements.
        BUS_IRQ_CMD: u32 = 0x030, unordered;
        /// Write masters whose input overran, by index.
        CCIF_VIOLATION: u32 = 0x064, unordered;
        /// Write masters whose image had another size than programmed.
        SIZE_VIOLATION: u32 = 0x070, unordered;
        /// Hardware context the multi-context registers address, full only.
        CONTEXT: u32 = 0x124, unordered;
    }
}

hw::regs! {
    /// One write master, relative to its window.
    pub map TFE1080_WM {
        /// Enable and mode.
        WM_CFG: u32 = 0x00;
        /// Buffer address over 256.
        WM_ADDR: u32 = 0x04;
        /// Buffer size over 256.
        WM_INCREMENT: u32 = 0x08;
        /// Lines and width.
        WM_SIZE: u32 = 0x0c;
        /// First column.
        WM_START: u32 = 0x10;
        /// Bytes per line.
        WM_STRIDE: u32 = 0x14;
        /// Sample format.
        WM_PACKER: u32 = 0x18;
        /// Address translation prefetch.
        WM_PREFETCH: u32 = 0x60;
        /// Prefetch window.
        WM_PREFETCH_MAX: u32 = 0x64;
        /// Low eight address bits.
        WM_ADDR_LOW: u32 = 0x70;
        /// Hardware context of the image, multi-context masters only.
        WM_CONTEXT: u32 = 0x78;
        /// Selects the constraint error report.
        WM_DEBUG_CFG: u32 = 0x7c;
        /// Constraint errors under that selection.
        WM_DEBUG_STATUS: u32 = 0x84;
        /// Address of the last finished buffer over 256.
        WM_DONE_ADDR: u32 = 0x90;
    }
}

/// Input overrun of a write master (`VIOLATION`).
pub const BUS_CCIF: u32 = 1 << 30;
/// Configuration a write master refuses (`CONS_VIOLATION`).
pub const BUS_CONSTRAINT: u32 = 1 << 28;
/// Image size mismatch.
pub const BUS_SIZE: u32 = 1 << 31;
/// `bus_err_irq_mask` of both tables.
pub const BUS_ERRORS: u32 = 0xd000_0000;
/// Bus interrupt in the top status (`top_irq_shift`).
pub const TOP_BUS: u32 = 1 << 0;
/// `enable_debug_status_1`: report constraint errors.
pub const REPORT_CONSTRAINTS: u32 = 11 << 8;
