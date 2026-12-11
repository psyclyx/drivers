//! The borrowed context a component method runs in.
//!
//! Linux threads a `struct e1000_hw *hw` through every function; it owns
//! the register mapping and all state. Here the state is split into the
//! owned components ([`crate::mac::Mac`], [`crate::phy::Phy`],
//! [`crate::nvm::Nvm`], the `intel_eth` semaphore) and the context is just
//! what a register sequence needs: the register block, the caller's clock
//! and sleep (for the waits), and the wait bounds. It is `Copy` and costs
//! nothing.

use core::time::Duration;

use hw::mmio::Access;
use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::regs::STATUS;

/// The borrowed context: `hal` for waits and sleeps, `regs` for BAR0, `t`
/// for the bounds.
pub struct Hw<'a, H: ?Sized, M> {
    /// The caller's clock, sleep and diagnostics.
    pub hal: &'a H,
    /// BAR0.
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

    /// `rd32(reg)`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `wr32(reg, v)`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `wrfl()`: a `STATUS` read that forces posted writes out.
    #[inline(always)]
    pub fn flush(&self) {
        let _ = self.regs.read(STATUS);
    }
    /// Does `STATUS` read all ones (the device has left the bus)?
    #[inline]
    pub fn is_gone(&self) -> bool {
        self.regs.read(STATUS).0 == u32::MAX
    }
    /// `Sleep::sleep`.
    #[inline]
    pub async fn sleep(&self, d: Duration) {
        self.hal.sleep(d).await;
    }
}
