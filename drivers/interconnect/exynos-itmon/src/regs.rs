//! ITMON v2 group controls and on-device capture RAM.
//! linux: zuma-itmon.c. Registers never publish system memory.
hw::regs! {
    /// One data or configuration network.
    pub map MAP {
        /// Global detection and interrupt enable.
        DBG_CTL: u32 = 0x1800, unordered;
        /// Entries awaiting service.
        ERR_LOG_STAT: u32 = 0x1804, unordered;
        /// Advance the read pointer.
        ERR_LOG_POP: u32 = 0x1808, unordered;
        /// Acknowledge error logging.
        ERR_LOG_CLR: u32 = 0x180c, unordered;
        /// Node reporting mask.
        ERR_LOG_EN_NODE: u32 = 0x1810, unordered;
        /// Error record.
        ERR_LOG_INFO_0: u32 = 0x1840, array(7,4), unordered;
        /// Per-target timeouts.
        TMOUT_CTL: u32 = 0x1900, array(13,4), unordered;
        /// Frozen transaction banks.
        TMOUT_FRZ_STAT: u32 = 0x1a00, unordered;
        /// Read and write capture selectors.
        TMOUT_POINT_ADDR: u32 = 0x1a40, array(2,0x20), unordered;
        /// Read-side ID followed by six payload words.
        TMOUT_ID: u32 = 0x1a44, array(7,4), unordered;
        /// Write-side ID followed by six payload words.
        TMOUT_WR_ID: u32 = 0x1a64, array(7,4), unordered;
        /// Detection range start.
        PRTCHK_START_ADDR_LOW: u32 = 0x1b00, unordered;
        /// Detection range end.
        PRTCHK_END_ADDR_LOW: u32 = 0x1b04, unordered;
        /// Upper address halves.
        PRTCHK_START_END_ADDR_UPPER: u32 = 0x1b08, unordered;
        /// Initiator checks.
        PRTCHK_M_CTL: u32 = 0x1c00, array(17,4), unordered;
        /// Target checks.
        PRTCHK_S_CTL: u32 = 0x1d00, array(17,4), unordered;
    }
}
/// Interrupt enable.
pub const INT_EN: u32 = 1;
/// Error capture.
pub const ERR_LOG_EN: u32 = 2;
/// Target timeout checks.
pub const TMOUT_EN: u32 = 4;
/// AXI protocol checks.
pub const PROT_CHK_EN: u32 = 8;
/// Fixed detection bit used by Linux itmon_en_global.
pub const FIXED_DET_EN: u32 = 32;
/// Read ID mismatch.
pub const RD_RESP_INT_EN: u32 = 1;
/// Write ID mismatch.
pub const WR_RESP_INT_EN: u32 = 2;
/// Read burst length.
pub const ARLEN_RLAST_INT_EN: u32 = 4;
/// Write burst length.
pub const AWLEN_WLAST_INT_EN: u32 = 8;
/// Address detector.
pub const INTEND_ACCESS_INT_EN: u32 = 16;
