//! The borrowed hardware context the asynchronous register protocols run
//! in, and the register helpers every concern shares.
//!
//! Linux threads `struct rtl8169_private *tp` through every function; it
//! owns the register mapping and all state. Here the state is split into
//! owned values ([`crate::phy::Phy`], the queues, the controller), a
//! register-only helper takes just the register block (`&impl Mmio`), and
//! an indirect-window protocol that waits (ERI, EPHY, CSI, OCP, MDIO) takes
//! a [`Hw`]: the caller's clock/sleep, the register block and the wait
//! bounds. `Hw` is `Copy`, costs nothing, and is itself an [`Mmio`], so a
//! register-only helper accepts it unchanged.

use core::time::Duration;

use hw::{Diag, Mmio, Sleep};

use crate::ctrl::Timeouts;
use crate::regs::{CHIP_CMD, TX_CONFIG};

/// The borrowed context an indirect-window protocol runs in.
pub struct Hw<'a, H: ?Sized, M> {
    /// The caller's clock, sleep and diagnostics.
    pub hal: &'a H,
    /// The MMIO BAR.
    pub regs: &'a M,
    /// Wait bounds.
    pub t: &'a Timeouts,
}

impl<H: ?Sized, M> Clone for Hw<'_, H, M> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<H: ?Sized, M> Copy for Hw<'_, H, M> {}

impl<'a, H: Sleep + Diag + ?Sized, M: Mmio> Hw<'a, H, M> {
    /// Bundle the borrows.
    #[inline(always)]
    pub fn new(hal: &'a H, regs: &'a M, t: &'a Timeouts) -> Self {
        Self { hal, regs, t }
    }

    /// `Sleep::sleep` (`fsleep`/`udelay`/`msleep`).
    #[inline]
    pub async fn sleep(&self, d: Duration) {
        self.hal.sleep(d).await;
    }
}

/// `Hw` reads and writes the BAR it borrows.
impl<H: ?Sized, M: Mmio> Mmio for Hw<'_, H, M> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.regs.read32(offset)
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.regs.write32(offset, value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        self.regs.read16(offset)
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        self.regs.write16(offset, value);
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        self.regs.read8(offset)
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        self.regs.write8(offset, value);
    }
    #[inline(always)]
    fn read64(&self, offset: usize) -> u64 {
        self.regs.read64(offset)
    }
    #[inline(always)]
    fn write64(&self, offset: usize, value: u64) {
        self.regs.write64(offset, value);
    }
}

/// The r8169 register idioms, on any register block.
pub trait RegsExt: Mmio + Sized {
    /// `r8169_mod_reg8_cond()`: set or clear `bits` in an 8-bit register,
    /// writing only if the value changes.
    #[inline]
    fn mod_reg8_cond(&self, reg: hw::Reg<u8>, bits: u8, cond: bool) {
        let old = self.read(reg);
        let new = if cond { old | bits } else { old & !bits };
        if new != old {
            self.write(reg, new);
        }
    }
    /// `rtl_mod_config2()`/`rtl_mod_config5()` and friends: clear then set
    /// in an 8-bit register, always writing.
    #[inline]
    fn mod_reg8(&self, reg: hw::Reg<u8>, clear: u8, set: u8) {
        let v = self.read(reg);
        self.write(reg, (v & !clear) | set);
    }
    /// `rtl_pci_commit()`: "Read an arbitrary register to commit a
    /// preceding PCI write" (`RTL_R8(tp, ChipCmd)`).
    #[inline(always)]
    fn pci_commit(&self) {
        let _ = self.read(CHIP_CMD);
    }
    /// Does `TxConfig` read all ones (the device has left the bus;
    /// `rtl_init_one()`, `rtl_task()`)?
    #[inline]
    fn is_gone(&self) -> bool {
        self.read(TX_CONFIG) == u32::MAX
    }
}

impl<M: Mmio> RegsExt for M {}
