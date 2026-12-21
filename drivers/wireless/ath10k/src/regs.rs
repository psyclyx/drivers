//! WCN3990 Copy Engines relative to the WMAC window.
//! linux: `ath10k/hw.c wcn3990_regs, wcn3990_ce_regs and ce.c shadow_sr_wr_ind_addr`.

hw::regs! {
    /// WCN3990 Copy Engines relative to the WMAC window.
    pub map CE {
        /// Shadow source ring doorbell.
        SHADOW_SR_WR_INDEX: u32 = 0x3_2000, array(12, 4);
        /// Adrastea shadow destination ring doorbell, slots 12 through 23.
        SHADOW_DR_WR_INDEX: u32 = 0x3_2030, array(12, 4);
        /// Source descriptor base, low word.
        SR_BASE_ADDR_LO: u32 = 0x24_0000, array(12, 4096), unordered;
        /// Source descriptor base, high bits.
        SR_BASE_ADDR_HI: u32 = 0x24_0004, array(12, 4096), unordered;
        /// Source ring size.
        SR_SIZE: u32 = 0x24_0008, array(12, 4096), unordered;
        /// Destination descriptor base, low word.
        DR_BASE_ADDR_LO: u32 = 0x24_000c, array(12, 4096), unordered;
        /// Destination descriptor base, high bits.
        DR_BASE_ADDR_HI: u32 = 0x24_0010, array(12, 4096), unordered;
        /// Destination ring size.
        DR_SIZE: u32 = 0x24_0014, array(12, 4096), unordered;
        /// Transfer size, swapping and DDR read-index updates.
        CTRL1: Control = 0x24_0018, array(12, 4096), unordered;
        /// Copy completion and watermark interrupt enables.
        HOST_IE: u32 = 0x24_002c, array(12, 4096), unordered;
        /// Host status, write one to clear.
        HOST_IS: Host = 0x24_0030, array(12, 4096), unordered;
        /// Error interrupt enables.
        MISC_IE: u32 = 0x24_0034, array(12, 4096), unordered;
        /// Miscellaneous errors, write one to clear.
        MISC_IS: Misc = 0x24_0038, array(12, 4096), unordered;
        /// Native source ring doorbell.
        SR_WR_INDEX: u32 = 0x24_003c, array(12, 4096);
        /// Destination ring doorbell.
        DR_WR_INDEX: u32 = 0x24_0040, array(12, 4096);
        /// Source read index.
        CURRENT_SRRI: u32 = 0x24_0044, array(12, 4096), unordered;
        /// Destination read index.
        CURRENT_DRRI: u32 = 0x24_0048, array(12, 4096), unordered;
        /// Source high and low watermarks.
        SR_WATERMARK: u32 = 0x24_004c, array(12, 4096), unordered;
        /// Destination high and low watermarks.
        DR_WATERMARK: u32 = 0x24_0050, array(12, 4096), unordered;
        /// Aggregated engine interrupt status.
        CE_WRAP_INTR_SUM: Wrapper = 0x24_c000, unordered;
        /// DDR read-index table, low word.
        CE_RRI_LOW: u32 = 0x24_c004;
        /// DDR read-index table, high bits.
        CE_RRI_HIGH: u32 = 0x24_c008;
    }
}
hw::bitfield! {
    /// Transfer size, swapping and DDR read-index updates.
    pub struct Control(u32) {
        DMAX: [0..16],
        SRC_RING_BYTE_SWAP: [17],
        DST_RING_BYTE_SWAP: [18],
        RRI: [19],
    }
}
hw::bitfield! {
    /// Host status, write one to clear.
    pub struct Host(u32) {
        COPY_COMPLETE: [0],
        SRC_RING_HIGH: [1],
        SRC_RING_LOW: [2],
        DST_RING_HIGH: [3],
        DST_RING_LOW: [4],
    }
}
hw::bitfield! {
    /// Miscellaneous errors, write one to clear.
    pub struct Misc(u32) {
        SRCR_OVERFLOW: [5],
        DSTR_OVERFLOW: [6],
        DSTR_MLEN_VIO: [7],
        AXI_ERR: [8],
        DSTR_ADD_ERR: [9],
    }
}
hw::bitfield! {
    /// Aggregated engine interrupt status.
    pub struct Wrapper(u32) {
        HOST_MSI: [12..24],
    }
}

/// Stride between adjacent engine blocks.
pub const STRIDE: usize = 4096;
/// HOST_IS bits belonging to the driver.
pub const HOST_MASK: u32 = 0x1f;
/// MISC_IS bits belonging to the driver.
pub const ERROR_MASK: u32 = 0x3e0;
