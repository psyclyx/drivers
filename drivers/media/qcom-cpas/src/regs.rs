//! CPAS top and camera NoC, relative to their separate windows.
//! Linux `cam_cpastop_get_hw_info` and `cpastop_v{520,540,545}_*.h`.
hw::regs! {
    /// Power and identification.
    pub map TOP {
        /// Camera family revision.
        CAMERA: u32 = 0x000, unordered;
        /// CPAS revision.
        CPAS: u32 = 0x004, unordered;
        /// Raw camera capability bits.
        CAPABILITIES: u32 = 0x008, unordered;
        /// Request quiescence by writing zero.
        Q_CTRL: u32 = 0x014, unordered;
        /// QACCEPTN in bit 0, QDENY in bit 1.
        Q_STATUS: u32 = 0x018, unordered;
        // Linux cam_tfe_csid530.h, top_tfe2_pix_pipe_fuse_reg and
        // top_tfe2_fuse_reg. CSID uses its second resource (CPAS TOP).
        /// Nonzero disables the third decoder's image pixel path.
        TFE2_PIXEL_DISABLE: u32 = 0xfe4, unordered;
        /// Nonzero disables the entire third frontend.
        TFE2_DISABLE: u32 = 0xfe8, unordered;
    }
}

hw::regs! {
    /// Camera NoC arbitration and error logger.
    pub map NOC {
        /// Front end 0 priority LUT low, high and urgency.
        TFE0_QOS: u32 = 0x030, array(3,4), unordered;
        /// Front end 0 danger and safe LUTs.
        TFE0_THRESHOLDS: u32 = 0x040, array(2,8), unordered;
        /// Offline processing engine priority LUT low, high and urgency.
        OPE_QOS: u32 = 0x430, array(3,4), unordered;
        /// Offline processing engine danger and safe LUTs.
        OPE_THRESHOLDS: u32 = 0x440, array(2,8), unordered;
        /// Mask of armed sideband inputs.
        SBM_ENABLE: u32 = 0xa40, unordered;
        /// Latched sideband faults.
        SBM_STATUS: u32 = 0xa48, unordered;
        /// Write one to clear.
        SBM_CLEAR: u32 = 0xa80, unordered;
        /// Error logger main control.
        ERR_CTL: u32 = 0xd08, unordered;
        /// Fault record valid.
        ERR_VALID: u32 = 0xd10, unordered;
        /// Release captured error.
        ERR_CLEAR: u32 = 0xd18, unordered;
        /// Four consecutive low and high dword pairs.
        ERR_LOG: u32 = 0xd20, array(8,4), unordered;
        /// Command dispatcher priority LUT low, high and urgency.
        CDM_QOS: u32 = 0xe30, array(3,4), unordered;
        /// Front end 1 priority LUT low, high and urgency.
        TFE1_QOS: u32 = 0x4030, array(3,4), unordered;
        /// Front end 1 danger and safe LUTs.
        TFE1_THRESHOLDS: u32 = 0x4040, array(2,8), unordered;
        /// Front end 2 priority LUT low, high and urgency.
        TFE2_QOS: u32 = 0x5030, array(3,4), unordered;
        /// Front end 2 danger and safe LUTs.
        TFE2_THRESHOLDS: u32 = 0x5040, array(2,8), unordered;
    }
}
