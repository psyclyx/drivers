//! The per-interrupt banks every GICD-layout frame shares, as operations
//! over an [`Mmio`]: `gic_poke_irq`/`gic_peek_irq`, `gic_configure_irq`,
//! `gic_irq_set_prio`, and the bulk set-up of `irq-gic-common.c`
//! (`gic_dist_config`, `gic_cpu_config`).
//!
//! `bank` is [`Bank::Normal`] or [`Bank::Extended`] and `index` the
//! position inside it ([`locate`](crate::wire::intid::locate)).

use pure_hw::Mmio;

use crate::regs::{GICD_INT_ACTLOW_LVLTRIG, GICD_INT_EN_CLR_X32, bank as b};
use crate::wire::intid::{Bank, Trigger, bit_reg, byte_reg, cfg_reg};
use crate::wire::prio::repeat_byte;

/// `gic_poke_irq`: write the interrupt's bit to the set/clear register at
/// `offset` (one of the [`bank`](crate::regs::bank) offsets).
#[inline(always)]
pub(crate) fn poke<M: Mmio>(m: &M, bank: Bank, offset: usize, index: u32) {
    let (off, mask) = bit_reg(bank.offset(offset), index);
    m.write32(off, mask);
}

/// `gic_peek_irq`.
#[inline(always)]
pub(crate) fn peek<M: Mmio>(m: &M, bank: Bank, offset: usize, index: u32) -> bool {
    let (off, mask) = bit_reg(bank.offset(offset), index);
    m.read32(off) & mask != 0
}

/// `gic_irq_set_prio`: one byte write.
#[inline(always)]
pub(crate) fn set_priority<M: Mmio>(m: &M, bank: Bank, index: u32, prio: u8) {
    m.write8(byte_reg(bank.offset(b::IPRIORITYR), index), prio);
}

/// The priority byte.
#[inline(always)]
pub(crate) fn priority<M: Mmio>(m: &M, bank: Bank, index: u32) -> u8 {
    m.read8(byte_reg(bank.offset(b::IPRIORITYR), index))
}

/// `gic_configure_irq`: read-modify-write the edge bit; `Ok` if the value
/// was already right or the write stuck, `Err` if the read-back differs
/// (a secure or fixed-configuration interrupt).
pub(crate) fn configure<M: Mmio>(m: &M, bank: Bank, index: u32, t: Trigger) -> Result<(), ()> {
    let (off, mask) = cfg_reg(bank.offset(b::ICFGR), index);
    let old = m.read32(off);
    let val = t.apply(old, mask);
    if val == old {
        return Ok(());
    }
    m.write32(off, val);
    if m.read32(off) == val {
        Ok(())
    } else {
        Err(())
    }
}

/// The trigger `ICFGR` reports.
pub(crate) fn trigger<M: Mmio>(m: &M, bank: Bank, index: u32) -> Trigger {
    let (off, mask) = cfg_reg(bank.offset(b::ICFGR), index);
    Trigger::read(m.read32(off), mask)
}

/// `gic_dist_config`: every SPI below `gic_irqs` level-triggered, at
/// `priority`, deactivated and disabled. SGIs and PPIs are left alone.
pub(crate) fn dist_config<M: Mmio>(m: &M, gic_irqs: u32, priority: u8) {
    for i in (32..gic_irqs).step_by(16) {
        m.write32(b::ICFGR + (i / 4) as usize, GICD_INT_ACTLOW_LVLTRIG);
    }
    for i in (32..gic_irqs).step_by(4) {
        m.write32(b::IPRIORITYR + i as usize, repeat_byte(priority));
    }
    for i in (32..gic_irqs).step_by(32) {
        m.write32(b::ICACTIVER + (i / 8) as usize, GICD_INT_EN_CLR_X32);
        m.write32(b::ICENABLER + (i / 8) as usize, GICD_INT_EN_CLR_X32);
    }
}

/// `gic_cpu_config`: the `nr` banked SGIs and PPIs deactivated, disabled,
/// and at `priority`.
pub(crate) fn cpu_config<M: Mmio>(m: &M, nr: u32, priority: u8) {
    for i in (0..nr).step_by(32) {
        m.write32(b::ICACTIVER + (i / 8) as usize, GICD_INT_EN_CLR_X32);
        m.write32(b::ICENABLER + (i / 8) as usize, GICD_INT_EN_CLR_X32);
    }
    for i in (0..nr).step_by(4) {
        m.write32(b::IPRIORITYR + i as usize, repeat_byte(priority));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn poke_peek_prio_cfg() {
        let m = ArrayMmio::<1024>::new();
        poke(&m, Bank::Normal, b::ISENABLER, 33);
        assert_eq!(m.word(0x104), 2);
        assert!(peek(&m, Bank::Normal, b::ISENABLER, 33));
        assert!(!peek(&m, Bank::Normal, b::ISENABLER, 34));
        set_priority(&m, Bank::Normal, 33, 0xa0);
        assert_eq!(m.word(0x420), 0xa000);
        assert_eq!(priority(&m, Bank::Normal, 33), 0xa0);
        assert_eq!(configure(&m, Bank::Normal, 33, Trigger::Edge), Ok(()));
        assert_eq!(m.word(0xc08), 1 << 3);
        assert_eq!(trigger(&m, Bank::Normal, 33), Trigger::Edge);
        assert_eq!(
            configure(&m, Bank::Normal, 33, Trigger::Edge),
            Ok(()),
            "unchanged"
        );
        assert_eq!(configure(&m, Bank::Normal, 33, Trigger::Level), Ok(()));
        assert_eq!(m.word(0xc08), 0);
        dist_config(&m, 64, 0xa0);
        assert_eq!(m.word(0xc08), 0);
        assert_eq!(m.word(0x420), 0xa0a0_a0a0);
        assert_eq!(m.word(0x41c), 0, "SGI/PPI priorities untouched");
        assert_eq!(m.word(0x184), !0);
        assert_eq!(m.word(0x384), !0);
        cpu_config(&m, 32, 0x80);
        assert_eq!(m.word(0x180), !0);
        assert_eq!(m.word(0x41c), 0x8080_8080);
    }
}
