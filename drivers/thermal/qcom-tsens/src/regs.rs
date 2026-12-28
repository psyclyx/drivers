//! linux: drivers/thermal/tsens2xxx.c, qcom/tsens-v2.c.
use crate::{Error, Result};
use hw::{Mmio, mmio::Reg};
hw::regs! {
    /// Secure root controls, read-only from the host.
    pub map SROT {
        /// Major, minor and step of the block.
        TSENS_HW_VER: u32 = 0x00, unordered;
        /// Enable and sensor mask.
        TSENS_CTRL: u32 = 0x04, unordered;
        /// Zero crossing set and reset thresholds.
        TSENS_TM_0C_THRESHOLDS: u32 = 0x1c, unordered;
    }
}
hw::regs! {
    /// Thermal monitor.
    pub map TM {
        /// Interrupt enables.
        TSENS_TM_INT_EN: u32 = 0x04, unordered;
        /// Upper and lower trip status.
        TSENS_TM_UPPER_LOWER_INT_STATUS: u32 = 0x08, unordered;
        /// Clear trip latches.
        TSENS_TM_UPPER_LOWER_INT_CLEAR: u32 = 0x0c, unordered;
        /// Disable trip sources.
        TSENS_TM_UPPER_LOWER_INT_MASK: u32 = 0x10, unordered;
        /// Critical sources and watchdog.
        TSENS_TM_CRITICAL_INT_STATUS: u32 = 0x14, unordered;
        /// Critical latch reset.
        TSENS_TM_CRITICAL_INT_CLEAR: u32 = 0x18, unordered;
        /// Mask critical sources.
        TSENS_TM_CRITICAL_INT_MASK: u32 = 0x1c, unordered;
        /// Programmable thresholds.
        TSENS_TM_SN_UPPER_LOWER_THRESHOLD: u32 = 0x20, array(16, 4), unordered;
        /// Critical temperature.
        TSENS_TM_SN_CRITICAL_THRESHOLD: u32 = 0x60, array(16, 4), unordered;
        /// Converted sample and events.
        TSENS_TM_SN_STATUS: u32 = 0xa0, array(16, 4), unordered;
        /// Zero crossing comparator.
        TSENS_TM_0C_INT_STATUS: u32 = 0xe0, unordered;
        /// First round complete.
        TSENS_TM_TRDY: u32 = 0xe4, unordered;
        /// Watchdog trigger count.
        TSENS_TM_WATCHDOG_LOG: u32 = 0x13c, unordered;
        /// Highest temperature so far, from version 3.1.
        TSENS_TM_PERSIST_MAX: u32 = 0x14c, unordered;
        /// Lowest temperature so far, from version 3.1.
        TSENS_TM_PERSIST_MIN: u32 = 0x150, unordered;
    }
}
/// Root enabled.
pub const TSENS_EN: u32 = 1;
/// Watchdog interrupt.
pub const TSENS_TM_CRITICAL_WD_BARK: u32 = 0x8000_0000;
/// End-of-cycle event.
pub const TSENS_TM_CRITICAL_CYCLE_MONITOR: u32 = 0x4000_0000;
/// Critical group.
pub const TSENS_TM_CRITICAL_INT_EN: u32 = 4;
/// Upper group.
pub const TSENS_TM_UPPER_INT_EN: u32 = 2;
/// Lower group.
pub const TSENS_TM_LOWER_INT_EN: u32 = 1;
/// Valid code.
pub const TSENS_TM_SN_STATUS_VALID_BIT: u32 = 0x0020_0000;
/// Critical trip.
pub const TSENS_TM_SN_STATUS_CRITICAL_STATUS: u32 = 0x0008_0000;
/// Upper trip.
pub const TSENS_TM_SN_STATUS_UPPER_STATUS: u32 = 0x0004_0000;
/// Lower trip.
pub const TSENS_TM_SN_STATUS_LOWER_STATUS: u32 = 0x0002_0000;
/// Last conversion.
pub const TSENS_TM_SN_LAST_TEMP_MASK: u32 = 0xfff;
/// Upper threshold.
pub const TSENS_TM_UPPER_THRESHOLD_MASK: u32 = 0x00ff_f000;
/// Lower threshold.
pub const TSENS_TM_LOWER_THRESHOLD_MASK: u32 = 0xfff;
/// Conversion round complete.
pub const TSENS_TM_TRDY_FIRST_ROUND_COMPLETE: u32 = 8;
#[inline]
pub(crate) fn read(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    match m.read(r) {
        u32::MAX => Err(Error::Gone),
        v => Ok(v),
    }
}

// Both halves of a sixteen-sensor bitmap can legitimately be all ones.
pub(crate) fn bitmap(m: &impl Mmio, r: Reg<u32>) -> Result<u32> {
    let v = m.read(r);
    if v == u32::MAX {
        read(m, TSENS_TM_INT_EN)?;
    }
    Ok(v)
}
pub(crate) fn pulse(m: &impl Mmio, r: Reg<u32>, bits: u32) {
    if bits != 0 {
        m.write(r, bits);
        m.write(r, 0);
    }
}

/// Write ordinary configuration fields and flush the posted write.
/// A mask can legitimately read as all ones. Check INT_EN in that case.
pub(crate) fn checked(m: &impl Mmio, r: Reg<u32>, value: u32, mask: u32) -> Result<()> {
    m.write(r, value);
    if (bitmap(m, r)? ^ value) & mask != 0 {
        return Err(crate::Fault::Readback(r.offset).into());
    }
    Ok(())
}
