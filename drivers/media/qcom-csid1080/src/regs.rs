//! Registers of the full and lite 10.8.0 decoder from
//! `cam_ife_csid_common_reg_v1.h` and `cam_ife_csid_lite_common_reg_v1.h`.
//! Both variants share [`CSID1080`]. A path block is relative to the base in
//! [`crate::wire::Row`].

hw::regs! {
    /// Registers outside the path blocks.
    pub map CSID1080 {
        /// Revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Reset scope and point.
        RESET_CFG: u32 = 0x108, unordered;
        /// Reset request.
        RESET_CMD: u32 = 0x10c, unordered;
        /// Applies staged acknowledgements.
        IRQ_CMD: u32 = 0x110, unordered;
        /// Paths that take over their registers.
        RUP_CMD: u32 = 0x114, unordered;
        /// Paths whose front end takes over its write addresses.
        AUP_CMD: u32 = 0x118, unordered;
        /// Applies both and selects the sensor mode bank.
        RUP_AUP_CMD: u32 = 0x11c, unordered;
        /// Exposure coupling of RDI and PPP, full variant only.
        SHDR_CFG: u32 = 0x124, unordered;
        /// Summary status.
        TOP_STATUS: u32 = 0x180, unordered;
        /// Summary enable.
        TOP_MASK: u32 = 0x184, unordered;
        /// Summary acknowledgement.
        TOP_CLEAR: u32 = 0x188, unordered;
        /// Second summary status.
        TOP2_STATUS: u32 = 0x190, unordered;
        /// Second summary enable.
        TOP2_MASK: u32 = 0x194, unordered;
        /// Second summary acknowledgement.
        TOP2_CLEAR: u32 = 0x198, unordered;
        /// Write master groups that finished a buffer.
        DONE_STATUS: u32 = 0x1a0, unordered;
        /// Buffer-done enable.
        DONE_MASK: u32 = 0x1a4, unordered;
        /// Buffer-done acknowledgement.
        DONE_CLEAR: u32 = 0x1a8, unordered;
        /// Receiver status.
        RX_STATUS: u32 = 0x1b0, unordered;
        /// Receiver enable.
        RX_MASK: u32 = 0x1b4, unordered;
        /// Receiver acknowledgement.
        RX_CLEAR: u32 = 0x1b8, unordered;
        /// Second receiver status.
        RX2_STATUS: u32 = 0x1c0, unordered;
        /// Second receiver enable.
        RX2_MASK: u32 = 0x1c4, unordered;
        /// Second receiver acknowledgement.
        RX2_CLEAR: u32 = 0x1c8, unordered;
        /// Status, enable and acknowledgement of the PPP path.
        PPP_IRQ: u32 = 0x1d0, array(3, 4), unordered;
        /// The same three words of each IPP context, 0x10 apart.
        IPP_IRQ: u32 = 0x1e4, array(12, 4), unordered;
        /// The same three words of each RDI path, 0x10 apart.
        RDI_IRQ: u32 = 0x224, array(20, 4), unordered;
        /// Context composition of the IPP interrupts, full variant only.
        IPP_COMPOSITE: u32 = 0x294, unordered;
        /// Lanes, link type and source.
        RX_CFG0: u32 = 0x880, unordered;
        /// Correction and channel width.
        RX_CFG1: u32 = 0x884, unordered;
        /// Packets received.
        RX_PACKETS: u32 = 0x8c0, unordered;
        /// Corrected headers.
        RX_ECC: u32 = 0x8c4, unordered;
        /// Payload checksum errors.
        RX_CRC: u32 = 0x8c8, unordered;
        /// Channel of the coupled RDI 0 (Oplus addition), full variant only.
        RX_MODE_ID: u32 = 0x8f0, unordered;
    }
}

hw::regs! {
    /// A raw path block. The first five words are also those of a pixel
    /// path.
    pub map CSID1080_PATH {
        /// Filter, decode format and enable.
        CFG0: u32 = 0x080, unordered;
        /// Third and fourth data type.
        TYPES1: u32 = 0x084, unordered;
        /// Resume and start mode.
        CTRL: u32 = 0x088, unordered;
        /// Second channel and data type.
        TYPES0: u32 = 0x090, unordered;
        /// Crop enables and output format.
        CFG1: u32 = 0x094, unordered;
        /// Lines after which the epoch interrupts fire.
        EPOCH: u32 = 0x0b4, unordered;
        /// First and last sample.
        HCROP: u32 = 0x0dc, unordered;
        /// First and last line.
        VCROP: u32 = 0x0e0, unordered;
    }
}

/// Reset finished, in [`TOP_STATUS`].
pub const RESET_DONE: u32 = 1 << 0;
/// The receiver status holds something.
pub const TOP_RX: u32 = 1 << 2;
/// The buffer-done status holds something.
pub const TOP_DONE: u32 = 1 << 3;
/// Sensor switched while a path was busy.
pub const TOP_SWITCH: u32 = 1 << 1;
/// Buffer-done of the composed contexts (`comp_subgrp0_mask`,
/// `comp_subgrp2_mask`).
pub const TOP_COMPOSITE_DONE: u32 = 3 << 24;
/// The second summary holds something.
pub const TOP_TOP2: u32 = 1 << 31;
/// The second receiver status holds something.
pub const RX_RX2: u32 = 1 << 31;

/// Receiver errors that end the stream.
pub const RX_FATAL: u32 = 0x25ff_f000;
/// Payload checksum error.
pub const RX_CRC_ERROR: u32 = 1 << 25;
/// A packet no path wants.
pub const RX_UNMAPPED: u32 = 1 << 27;

/// `rst_cmd_hw_reset_complete_val`.
pub const RESET_HARDWARE: u32 = 1;
/// `rst_cmd_sw_reset_complete_val`.
pub const RESET_SOFTWARE: u32 = 2;
/// `rst_cmd_irq_ctrl_only_val`.
pub const RESET_IRQ: u32 = 4;
/// Reset now instead of at the frame boundary.
pub const RESET_NOW: u32 = 1;
/// Reset the whole decoder instead of the paths.
pub const RESET_ALL: u32 = 1 << 4;

/// Path status: frame end.
pub const EOF: u32 = 1 << 3;
/// Path status: frame start.
pub const SOF: u32 = 1 << 4;
/// Path status: a register update came too late.
pub const RUP_MISS: u32 = 1 << 8;
/// Path status: first epoch line.
pub const EPOCH0: u32 = 1 << 21;
/// Path status: registers taken over.
pub const RUP_DONE: u32 = 1 << 23;
/// Path errors the image pipeline survives.
pub const PATH_WARN: u32 = 0x1200_0000;
/// Every path status bit.
pub const PATH_ALL: u32 = 0xffff;
