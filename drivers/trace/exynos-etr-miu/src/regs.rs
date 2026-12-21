//! Register window. linux: f_etr_miu.c.
hw::regs! {
    /// ETR MIU read-side registers.
    pub map MAP {
        /// Interface state.
        ETR_MIU_ON: u32 = 0x20, unordered;
        /// Drain control.
        ETR_MEM_CTRL_RD: u32 = 0x38;
        /// Two DWC3 transfer request blocks.
        ETR_DESC_ROM_RD: u32 = 0x80, array(8,4);
    }
}
/// ETR_MIU_ON__IDLE.
pub const IDLE: u32 = 1 << 4;
/// ETR_MEM_CTRL_RD__DRAIN.
pub const DRAIN: u32 = 1;
