//! SysMMU version 9. VM slots are 4 KiB apart.
use crate::{Error, Fault, Result};
use hw::{Mmio, Reg};
hw::regs! {
    /// Common, stream and context register file.
    pub map SYSMMU {
        /// Global control.
        CTRL: u32 = 0x0000, unordered;
        /// Global status.
        STATUS: u32 = 0x0008, unordered;
        /// Hardware version.
        VERSION: u32 = 0x0034, unordered;
        /// Virtual machines.
        NUM_CONTEXT: u32 = 0x0100, unordered;
        /// Context count for each VM.
        NUM_CONTEXT_PER_VM: u32 = 0x0140, array(8, 4), unordered;
        /// TLB selection and prefetch.
        STREAM_CFG: u32 = 0x2000, array(255, 0x10), unordered;
        /// Match direction and validity.
        STREAM_MATCH_CFG: u32 = 0x2004, array(255, 0x10), unordered;
        /// SID comparison value.
        STREAM_MATCH_SID: u32 = 0x2008, array(255, 0x10), unordered;
        /// SID comparison mask.
        STREAM_MATCH_MASK: u32 = 0x200c, array(255, 0x10), unordered;
        /// Select a private MMU.
        PMMU_INDICATOR: u32 = 0x2ffc, unordered;
        /// Private MMU geometry.
        PMMU_INFO: u32 = 0x3000, unordered;
        /// Shared walker geometry.
        SWALKER_INFO: u32 = 0x3004, unordered;
        /// VM translation control.
        CTRL_VM: u32 = 0x8000, array(8, 0x1000);
        /// Invalidate all translations.
        ALL_INV_VM: u32 = 0x8010, array(8, 0x1000);
        /// First virtual page.
        INV_START_VM: u32 = 0x8020, array(8, 0x1000), unordered;
        /// Last virtual page and trigger.
        INV_END_VM: u32 = 0x8024, array(8, 0x1000);
        /// Pending faults.
        FAULT_STATUS_VM: u32 = 0x8060, array(8, 0x1000), unordered;
        /// W1C acknowledgement.
        FAULT_CLEAR_VM: u32 = 0x8064, array(8, 0x1000), unordered;
        /// Fault virtual address.
        FAULT_VA_VM: u32 = 0x8070, array(8, 0x1000), unordered;
        /// Address extension and AXI attributes.
        FAULT_INFO0_VM: u32 = 0x8074, array(8, 0x1000), unordered;
        /// AXI master.
        FAULT_INFO1_VM: u32 = 0x8078, array(8, 0x1000), unordered;
        /// PMMU and stream.
        FAULT_INFO2_VM: u32 = 0x807c, array(8, 0x1000), unordered;
        /// First-level table PPN.
        FLPT_BASE_VM: u32 = 0x8404, array(8, 0x1000);
        /// Context attributes.
        ATTRIBUTE_VM: u32 = 0x8408, array(8, 0x1000), unordered;
    }
}
/// Offset relative to VID zero.
#[inline]
#[must_use]
pub const fn vm(reg: Reg<u32>, vid: u8) -> Reg<u32> {
    reg.at(vid as usize, 4096)
}
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

pub(crate) fn checked(m: &impl Mmio, reg: Reg<u32>, v: u32) -> Result<()> {
    m.write(reg, v);
    // A match SID or mask can itself be all ones. Confirm presence at
    // the fixed version register before accepting that readback.
    let got = m.read(reg);
    if got == u32::MAX {
        read(m, VERSION)?;
    }
    if got != v {
        return Err(Fault::Write(reg.offset).into());
    }
    Ok(())
}
