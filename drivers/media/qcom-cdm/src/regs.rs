//! CDM registers and FIFO bank strides from `cam_cdm_hw_reg_2_1.h` and
//! `cam_cdm_hw_reg_2_2.h`.
use crate::Fifo;
use hw::Reg;
/// Version reported by CDM 2.1.
pub const V21: u32 = 0x2001_0000;
/// Version reported by CDM 2.2, the real-time dispatchers of SM8850.
/// `cam_cdm_hw_reg_2_2.h` has the bank layout of 2.1 and adds
/// [`CORE_STATUS`].
pub const V22: u32 = 0x2002_0000;
/// `pause_core_done_mask` of [`CORE_STATUS`].
pub const PAUSED: u32 = 1 << 1;
/// Whether the driver knows this revision.
#[must_use]
pub const fn known(version: u32) -> bool {
    matches!(version & 0xffff_0000, V21 | V22)
}
/// Whether the revision reports a completed pause, Linux
/// `CAM_CDM_CAP_PAUSE_CORE`.
#[must_use]
pub const fn reports_pause(version: u32) -> bool {
    version & 0xffff_0000 == V22
}
hw::regs! {
    /// Command dispatcher 2.1 and 2.2.
    pub map CDM {
        /// Dispatcher revision.
        HW_VERSION: u32 = 0x000, unordered;
        /// Core reset and per-FIFO flush.
        RST_CMD: u32 = 0x010, unordered;
        /// Clock gating.
        CGC_CFG: u32 = 0x014, unordered;
        /// AHB and arbitration mode.
        CORE_CFG: u32 = 0x018, unordered;
        /// Enable and pause.
        CORE_EN: u32 = 0x01c, unordered;
        /// Fetch control.
        FE_CFG: u32 = 0x020, unordered;
        /// Pause acknowledgment, 2.2 only.
        CORE_STATUS: u32 = 0x028, unordered;
        /// One bit per context with a pending unmasked interrupt.
        IRQ_CONTEXT_STATUS: u32 = 0x02c, unordered;
        /// Enabled interrupt bits.
        IRQ_MASK: u32 = 0x030, array(4,0x100), unordered;
        /// Stage W1C acknowledgments.
        IRQ_CLEAR: u32 = 0x034, array(4,0x100), unordered;
        /// Commit acknowledgments.
        IRQ_CLEAR_CMD: u32 = 0x038, array(4,0x100), unordered;
        /// Stage test interrupts.
        IRQ_SET: u32 = 0x03c, array(4,0x100), unordered;
        /// Commit test interrupts.
        IRQ_SET_CMD: u32 = 0x040, array(4,0x100), unordered;
        /// Latched event bits.
        IRQ_STATUS: u32 = 0x044, array(4,0x100), unordered;
        /// Command list DMA base.
        BL_FIFO_BASE: u32 = 0x050, array(4,0x100), unordered;
        /// Byte length minus one, arbitration and tag.
        BL_FIFO_LEN: u32 = 0x054, array(4,0x100), unordered;
        /// Publish a command list.
        BL_FIFO_STORE: u32 = 0x058, array(4,0x100);
        /// FIFO depth.
        BL_FIFO_CFG: u32 = 0x05c, array(4,0x100), unordered;
        /// FIFO readback selector.
        BL_FIFO_RB: u32 = 0x060, unordered;
        /// Selected list address.
        BL_FIFO_BASE_RB: u32 = 0x064, unordered;
        /// Selected length word.
        BL_FIFO_LEN_RB: u32 = 0x068, unordered;
        /// Two nine-bit pending counts per dword.
        PENDING_REQ: u32 = 0x06c, array(2,4), unordered;
        /// Inline completion tags, one byte per context.
        USR_DATA: u32 = 0x080, unordered;
        /// Active event wait.
        WAIT_STATUS: u32 = 0x084, unordered;
        /// Composite event status.
        COMP_WAIT_STATUS: u32 = 0x088, array(2,4), unordered;
        /// Scratch registers.
        SCRATCH: u32 = 0x090, array(12,4), unordered;
        /// Most recent AHB target.
        LAST_AHB_ADDR: u32 = 0x0d0, unordered;
        /// Most recent AHB data.
        LAST_AHB_DATA: u32 = 0x0d4, unordered;
        /// Debug selection.
        CORE_DEBUG: u32 = 0x0d8, unordered;
        /// Faulting bus address.
        LAST_AHB_ERR_ADDR: u32 = 0x0e0, unordered;
        /// Faulting data word.
        LAST_AHB_ERR_DATA: u32 = 0x0e4, unordered;
        /// Active list address.
        CURRENT_BL_BASE: u32 = 0x0e8, unordered;
        /// Active list length and owner.
        CURRENT_BL_LEN: u32 = 0x0ec, unordered;
        /// Current register base.
        CURRENT_USED_AHB_BASE: u32 = 0x0f0, unordered;
        /// Core debug state.
        DEBUG_STATUS: u32 = 0x0f4, unordered;
        /// Bus signature configuration.
        BUS_MISR_CFG: u32 = 0x100, array(2,4), unordered;
        /// Bus signature.
        BUS_MISR_RD_VAL: u32 = 0x108, unordered;
        /// Performance control.
        PERF_MON_CTRL: u32 = 0x110, array(2,0x10), unordered;
        /// Performance counter 0.
        PERF_MON_0: u32 = 0x114, array(2,0x10), unordered;
        /// Performance counter 1.
        PERF_MON_1: u32 = 0x118, array(2,0x10), unordered;
        /// Performance counter 2.
        PERF_MON_2: u32 = 0x11c, array(2,0x10), unordered;
        /// Last three fetched words.
        ICL_LAST_DATA: u32 = 0x1c0, array(3,4), unordered;
        /// Invalid instruction.
        ICL_INV_DATA: u32 = 0x1cc, unordered;
        /// Invalid instruction list.
        ICL_INV_BL_ADDR: u32 = 0x1d0, unordered;
        /// Instruction status.
        ICL_STATUS: u32 = 0x1d8, unordered;
        /// Spare.
        SPARE: u32 = 0x3fc, unordered;
    }
}

impl Fifo {
    /// Register in this context's bank.
    #[must_use]
    #[inline]
    pub const fn reg(self, first: Reg<u32>) -> Reg<u32> {
        first.at(self as usize, 0x100)
    }
    /// Pending-count register shared with the adjacent context.
    #[must_use]
    #[inline]
    pub const fn pending_reg(self) -> Reg<u32> {
        PENDING_REQ.at(self as usize / 2, 4)
    }
}
