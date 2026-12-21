//! kvm_s2mpu.h non-secure v9 offsets.
use crate::{Error, Result};
use hw::{Mmio, Reg};
hw::regs! {
    /// Non-secure stage-2 memory protection unit.
    pub map S2MPU {
        /// Transaction checking mode.
        CTRL0: u32 = 0x0, unordered;
        /// Protection table walker settings.
        CFG_MPTW_ATTRIBUTE: u32 = 0x10, unordered;
        /// Enable interrupt lines.
        INTERRUPT_ENABLE_PER_VID_SET: u32 = 0x20, unordered;
        /// Fault acknowledgement.
        INTERRUPT_CLEAR: u32 = 0x2c, unordered;
        /// Enable protection.
        CTRL_PROT_EN_PER_VID_SET: u32 = 0x50;
        /// Revision.
        VERSION: u32 = 0x60, unordered;
        /// Busy and invalidation status.
        STATUS: u32 = 0x68, unordered;
        /// Error response selection.
        CTRL_ERR_RESP_T_PER_VID_SET: u32 = 0x70, unordered;
        /// Hardware contexts.
        NUM_CONTEXT: u32 = 0x100, unordered;
        /// Context allocation.
        CONTEXT_CFG_VALID_VID: u32 = 0x104, unordered;
        /// Invalidate all.
        ALL_INVALIDATION: u32 = 0x1000;
        /// Range trigger.
        RANGE_INVALIDATION: u32 = 0x1020;
        /// First 4 KiB page.
        RANGE_INVALIDATION_START_PPN: u32 = 0x1024, unordered;
        /// Last 4 KiB page.
        RANGE_INVALIDATION_END_PPN: u32 = 0x1028, unordered;
        /// Embedded sync command.
        INVALIDATION_BARRIER_CMD: u32 = 0x102c, unordered;
        /// Embedded sync completion.
        INVALIDATION_BARRIER_COMP: u32 = 0x1030, unordered;
        /// Pending VID mask.
        FAULT_STATUS: u32 = 0x2000, unordered;
        /// Fault physical address low.
        FAULT_PA_LOW: u32 = 0x2004, array(8, 32), unordered;
        /// Fault physical address high.
        FAULT_PA_HIGH: u32 = 0x2008, array(8, 32), unordered;
        /// Cause and access attributes.
        FAULT_INFO: u32 = 0x2010, array(8, 32), unordered;
        /// AXI ID.
        FAULT_INFO1: u32 = 0x2014, array(8, 32), unordered;
        /// PMMU and stream.
        FAULT_INFO2: u32 = 0x2018, array(8, 32), unordered;
        /// Secondary table address in 16-byte units.
        L1ENTRY_L2TABLE_ADDR: u32 = 0x4000, array(512, 8);
        /// Region protection or secondary-table link.
        L1ENTRY_ATTR: u32 = 0x4004, array(512, 8);
    }
}
hw::regs! {
    /// External sync window, already offset to stage 2.
    pub map SYNC {
        /// Start barrier.
        SYNC_CMD: u32 = 0x0, unordered;
        /// Complete.
        SYNC_COMP: u32 = 0x4, unordered;
    }
}
/// L1 slot address for a VM and physical gigabyte.
#[must_use]
pub const fn l1(reg: Reg<u32>, vid: u8, gb: u8) -> Reg<u32> {
    reg.at(vid as usize * 64 + gb as usize, 8)
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
