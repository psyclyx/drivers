//! The borrowed context a register sequence runs in.
//!
//! Linux threads a `struct ixgbe_hw *hw` through every function: the
//! register mapping, the `mvals` offsets and every piece of state. Here
//! the state is split into owned components ([`Semaphore`](crate::sem::Semaphore),
//! [`Nvm`](crate::nvm::Nvm), [`Phy`](crate::phy::Phy), [`Mac`](crate::mac::Mac))
//! and the context is only what a sequence needs to touch the device: the
//! register block, the caller's clock and sleep, the wait bounds and the
//! MAC's row. It is `Copy` and costs nothing.

use core::time::Duration;

use hw::mmio::Access;
use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::quirks::MacInfo;
use crate::regs::STATUS;

/// The borrowed context: `hal` for waits and sleeps, `regs` for BAR0, `t`
/// for the bounds, `mac` for the per-generation data.
pub struct Hw<'a, H: ?Sized, M> {
    /// The caller's clock, sleep and diagnostics.
    pub hal: &'a H,
    /// BAR0.
    pub regs: &'a M,
    /// Wait bounds and fixed delays.
    pub t: &'a Timeouts,
    /// The MAC's row.
    pub mac: &'a MacInfo,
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
    pub fn new(hal: &'a H, regs: &'a M, t: &'a Timeouts, mac: &'a MacInfo) -> Self {
        Self { hal, regs, t, mac }
    }

    /// `IXGBE_READ_REG`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `IXGBE_WRITE_REG`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `IXGBE_WRITE_FLUSH`: a `STATUS` read that forces posted writes out.
    #[inline(always)]
    pub fn flush(&self) {
        let _ = self.regs.read(STATUS);
    }
    /// Does `STATUS` read all ones (`ixgbe_removed()`: the device has left
    /// the bus)?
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
