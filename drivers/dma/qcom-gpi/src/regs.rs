//! msm_gpi_mmio.h. Bind a 16 KiB execution-environment window.
//! `qcom,gpi-ee-offset` is subtracted from the original GPITOP offsets.
use crate::{Error, Fault, Result};
use hw::{Mmio, Reg};
hw::regs! {
    /// One instance, relative to CH0_CNTXT_0.
    pub map GPII {
        /// Transfer ring geometry and channel state.
        CH_CNTXT_0: u32 = 0x00, array(2, 128), unordered;
        /// Transfer ring byte length.
        CH_R_LENGTH: u32 = 0x04, array(2, 128), unordered;
        /// Transfer ring base low.
        CH_RING_BASE_LSB: u32 = 0x08, array(2, 128), unordered;
        /// Transfer ring base high.
        CH_RING_BASE_MSB: u32 = 0x0c, array(2, 128), unordered;
        /// Device transfer pointer low.
        CH_RING_RP_LSB: u32 = 0x10, array(2, 128), unordered;
        /// Device transfer pointer high.
        CH_RING_RP_MSB: u32 = 0x14, array(2, 128), unordered;
        /// Published transfer pointer low.
        CH_RING_WP_LSB: u32 = 0x18, array(2, 128), unordered;
        /// Published transfer pointer high.
        CH_RING_WP_MSB: u32 = 0x1c, array(2, 128), unordered;
        /// Scheduling weight.
        CH_QOS: u32 = 0x5c, array(2, 128), unordered;
        /// Pair, protocol and serial engine.
        CH_SCRATCH_0: u32 = 0x60, array(2, 128), unordered;
        /// Channel scratch word 1.
        CH_SCRATCH_1: u32 = 0x64, array(2, 128), unordered;
        /// Channel scratch word 2.
        CH_SCRATCH_2: u32 = 0x68, array(2, 128), unordered;
        /// Channel scratch word 3.
        CH_SCRATCH_3: u32 = 0x6c, array(2, 128), unordered;
        /// Event ring geometry and state.
        EV_CNTXT_0: u32 = 0x1000, unordered;
        /// Event ring byte length.
        EV_R_LENGTH: u32 = 0x1004, unordered;
        /// Event ring base low.
        EV_RING_BASE_LSB: u32 = 0x1008, unordered;
        /// Event ring base high.
        EV_RING_BASE_MSB: u32 = 0x100c, unordered;
        /// Device event cursor.
        EV_RING_RP_LSB: u32 = 0x1010, unordered;
        /// Device event cursor high.
        EV_RING_RP_MSB: u32 = 0x1014, unordered;
        /// Recycled event cursor.
        EV_RING_WP_LSB: u32 = 0x1018, unordered;
        /// Recycled event cursor high.
        EV_RING_WP_MSB: u32 = 0x101c, unordered;
        /// Interrupt moderation.
        EV_RING_INT_MOD: u32 = 0x1020, unordered;
        /// MSI vector.
        EV_RING_INTVEC: u32 = 0x1024, unordered;
        /// MSI address low.
        EV_RING_MSI_LSB: u32 = 0x1028, unordered;
        /// MSI address high.
        EV_RING_MSI_MSB: u32 = 0x102c, unordered;
        /// Event update address low.
        EV_RING_RP_UPDATE_LSB: u32 = 0x1030, unordered;
        /// Event update address high.
        EV_RING_RP_UPDATE_MSB: u32 = 0x1034, unordered;
        /// Transfer producer pointer.
        CH_DOORBELL_0: u32 = 0x2000, array(2, 8);
        /// Transfer pointer upper bits.
        CH_DOORBELL_1: u32 = 0x2004, array(2, 8), unordered;
        /// Recycled event pointer.
        EV_CH_DOORBELL_0: u32 = 0x2100;
        /// Event pointer upper bits.
        EV_CH_DOORBELL_1: u32 = 0x2104, unordered;
        /// Channel state command.
        CH_CMD: u32 = 0x3008;
        /// Event ring state command.
        EV_CH_CMD: u32 = 0x3010;
        /// Interrupt classes.
        CNTXT_TYPE_IRQ: u32 = 0x3080, unordered;
        /// Enabled interrupt classes.
        CNTXT_TYPE_IRQ_MSK: u32 = 0x3088, unordered;
        /// Channel control completion.
        CNTXT_SRC_GPII_CH_IRQ: u32 = 0x3090, unordered;
        /// Event ring command completion.
        CNTXT_SRC_EV_CH_IRQ: u32 = 0x3094, unordered;
        /// Channel interrupt enables.
        CNTXT_SRC_CH_IRQ_MSK: u32 = 0x3098, unordered;
        /// Event control interrupt enables.
        CNTXT_SRC_EV_CH_IRQ_MSK: u32 = 0x309c, unordered;
        /// Clear channel interrupts.
        CNTXT_SRC_CH_IRQ_CLR: u32 = 0x30a0, unordered;
        /// Clear event control interrupts.
        CNTXT_SRC_EV_CH_IRQ_CLR: u32 = 0x30a4, unordered;
        /// Event available.
        CNTXT_SRC_IEOB_IRQ: u32 = 0x30b0, unordered;
        /// Event notification mask.
        CNTXT_SRC_IEOB_IRQ_MSK: u32 = 0x30b8, unordered;
        /// Clear event notification.
        CNTXT_SRC_IEOB_IRQ_CLR: u32 = 0x30c0, unordered;
        /// Global interrupt status.
        CNTXT_GLOB_IRQ_STTS: u32 = 0x3100, unordered;
        /// Global interrupts.
        CNTXT_GLOB_IRQ_EN: u32 = 0x3108, unordered;
        /// Clear global interrupt.
        CNTXT_GLOB_IRQ_CLR: u32 = 0x3110, unordered;
        /// General status.
        CNTXT_GPII_IRQ_STTS: u32 = 0x3118, unordered;
        /// General interrupts.
        CNTXT_GPII_IRQ_EN: u32 = 0x3120, unordered;
        /// Clear general interrupt.
        CNTXT_GPII_IRQ_CLR: u32 = 0x3128, unordered;
        /// Interrupt delivery mode.
        CNTXT_INTSET: u32 = 0x3180, unordered;
        /// MSI base low.
        CNTXT_MSI_BASE_LSB: u32 = 0x3188, unordered;
        /// MSI base high.
        CNTXT_MSI_BASE_MSB: u32 = 0x318c, unordered;
        /// Latched error.
        ERROR_LOG: u32 = 0x3200, unordered;
        /// Clear error.
        ERROR_LOG_CLR: u32 = 0x3210, unordered;
        /// Instance scratch word 0.
        CNTXT_SCRATCH_0: u32 = 0x3400, unordered;
        /// Instance scratch word 1.
        CNTXT_SCRATCH_1: u32 = 0x3404, unordered;
    }
}
/// Writable context fields exclude controller state, EE and channel ID.
pub(crate) const CH_CONFIG: u32 = 0xff07_c00f;
pub(crate) const EV_CONFIG: u32 = 0xff01_000f;

/// Check only stable configuration fields, never command or doorbell writes.
pub(crate) fn fields(m: &impl Mmio, r: Reg<u32>, value: u32, mask: u32) -> Result<()> {
    m.write(r, value);
    let actual = m.read(r);
    // All ones can be a valid upper ring address.
    if actual == u32::MAX {
        read(m, CNTXT_TYPE_IRQ)?;
    }
    if actual & mask != value {
        return Err(Fault::Write(r.offset).into());
    }
    Ok(())
}

pub(crate) fn checked(m: &impl Mmio, r: Reg<u32>, value: u32) -> Result<()> {
    fields(m, r, value, u32::MAX)
}

/// Size of an instance window.
pub const BYTES: usize = 0x4000;
/// Locate one assigned instance within a platform mapping.
#[must_use]
pub const fn instance(ee_offset: usize, index: u8, len: usize) -> Option<usize> {
    if ee_offset > 0x20000 || !ee_offset.is_multiple_of(BYTES) {
        return None;
    }
    let offset = 0x20000 - ee_offset + BYTES * index as usize;
    if offset + BYTES > len {
        None
    } else {
        Some(offset)
    }
}

#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}
