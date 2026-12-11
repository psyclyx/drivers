//! The Intel LPSS wrapper around a DesignWare I2C function
//! (`drivers/mfd/intel-lpss.c`): the private register block at BAR 0
//! offset 0x200 that holds the function in reset until the MFD driver
//! releases it. On an LPSS function ([`crate::Board::is_lpss`]) call
//! [`init`] before [`Controller::new`](crate::Controller::new): the
//! DesignWare registers do not answer while the function is in reset.
//!
//! The LPSS clock tree, LTR values and the iDMA engine are the caller's.

use pure_hw::Mmio;

use crate::regs::{
    LPSS_PRIV_CAPS, LPSS_PRIV_OFFSET, LPSS_PRIV_REMAP_ADDR, LPSS_PRIV_RESETS,
    LPSS_PRIV_RESETS_FUNC, LPSS_PRIV_RESETS_IDMA,
};

/// `intel_lpss_init_dev` for an I2C function: put it in reset, bring it
/// out (`intel_lpss_deassert_reset`: function and iDMA), and program
/// `LPSS_PRIV_REMAP_ADDR` with the BAR's bus address
/// (`intel_lpss_set_remap_addr`, `lo_hi_writeq`: low half first).
/// `regs` is BAR 0.
// linux: intel_lpss_init_dev(), intel_lpss_deassert_reset(), intel_lpss_set_remap_addr()
pub fn init<M: Mmio>(regs: &M, bar_addr: u64) {
    let p = LPSS_PRIV_OFFSET;
    regs.write32(p + LPSS_PRIV_RESETS, 0);
    regs.write32(
        p + LPSS_PRIV_RESETS,
        LPSS_PRIV_RESETS_FUNC | LPSS_PRIV_RESETS_IDMA,
    );
    regs.write32(p + LPSS_PRIV_REMAP_ADDR, bar_addr as u32);
    regs.write32(p + LPSS_PRIV_REMAP_ADDR + 4, (bar_addr >> 32) as u32);
}

/// `LPSS_PRIV_CAPS`: the private capabilities word (type in bits 7:4,
/// `LPSS_PRIV_CAPS_NO_IDMA` in bit 8).
pub fn caps<M: Mmio>(regs: &M) -> u32 {
    regs.read32(LPSS_PRIV_OFFSET + LPSS_PRIV_CAPS)
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn writes_reset_then_remap() {
        let m = ArrayMmio::<0x100>::new();
        init(&m, 0x1_fe00_0000);
        assert_eq!(m.word(0x204), 0x7);
        assert_eq!(m.word(0x240), 0xfe00_0000);
        assert_eq!(m.word(0x244), 0x1);
        assert_eq!(caps(&m), 0);
    }
}
