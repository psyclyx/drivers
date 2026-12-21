//! Register views. The full window starts at the SSMT block.
//! Identity and cache subwindows start at VID_R and PID_R respectively.
//! See Linux gxp-gsx01-ssmt.h and mfc_slc.c.

hw::regs! {
    /// Full non-secure stream mapping registers.
    pub map SSMT {
        /// Clamped versus client-supplied stream selection.
        CFG: u32 = 0x004, unordered;
        /// Read transactions, virtual ID.
        VID_R: u32 = 0x1000, array(128, 4), unordered;
        /// Write transactions, virtual ID.
        VID_W: u32 = 0x1200, array(128, 4), unordered;
        /// Physical system cache partition for reads.
        PID_R: u32 = 0x4000, array(128, 4), unordered;
        /// Physical system cache partition for writes.
        PID_W: u32 = 0x4200, array(128, 4), unordered;
        /// AXI cache policy.
        AXCACHE: u32 = 0x4400, array(128, 4), unordered;
        /// Read allocation override.
        ALLOC_R: u32 = 0x4600, array(128, 4), unordered;
        /// Write allocation override.
        ALLOC_W: u32 = 0x4800, array(128, 4), unordered;
    }
}

hw::regs! {
    /// Virtual-ID subwindow.
    pub map ID_WINDOW {
        /// Read transactions, virtual ID.
        ID_VID_R: u32 = 0x000, array(128, 4), unordered;
        /// Write transactions, virtual ID.
        ID_VID_W: u32 = 0x200, array(128, 4), unordered;
    }
}

hw::regs! {
    /// Cache partition subwindow.
    pub map CACHE_WINDOW {
        /// Physical system cache partition for reads.
        CACHE_PID_R: u32 = 0x000, array(128, 4), unordered;
        /// Physical system cache partition for writes.
        CACHE_PID_W: u32 = 0x200, array(128, 4), unordered;
        /// AXI cache policy.
        CACHE_AXCACHE: u32 = 0x400, array(128, 4), unordered;
        /// Read allocation override.
        CACHE_ALLOC_R: u32 = 0x600, array(128, 4), unordered;
        /// Write allocation override.
        CACHE_ALLOC_W: u32 = 0x800, array(128, 4), unordered;
    }
}
