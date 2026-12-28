//! Measurement table and debug words of the processor.
hw::regs! {
    /// Page behind the firmware image. The hypervisor takes it away from
    /// this side at some point after the start.
    pub map IAR {
        /// Expected measurement of the firmware.
        SAVED_FW: u32 = 0x00, array(4, 4);
        /// Measurement by the boot ROM.
        CALC_FW: u32 = 0x10, array(4, 4);
        /// Expected and actual measurement of seven applications, in turn.
        APPS: u32 = 0x20, array(56, 4);
    }
}
hw::regs! {
    /// General purpose words that one mailbox shows to Linux.
    /// linux: SP_SCSR_MBn_SP2CL_GP0.
    pub map SP2CL {
        /// First word.
        GP0: u32 = 0x0, unordered;
        /// Second word.
        GP1: u32 = 0x4, unordered;
    }
}
