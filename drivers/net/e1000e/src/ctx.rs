//! The borrowed environment every component method runs in.
//!
//! Linux threads a `struct e1000_hw *hw` through every function; it owns
//! the register mapping and all state. Here the state is split into the
//! owned components ([`crate::mac::Mac`], [`crate::phy::Phy`],
//! [`crate::nvm::Nvm`], [`crate::sem::Semaphore`], [`crate::chip::Chip`])
//! and the *environment* is only borrows: the caller's clock/sleep/log
//! (`H: Sleep + Diag`), the register block (`M: Mmio`), the ICH flash
//! window if the part has one, and the configured bounds and retry
//! counts. It is `Copy`, costs nothing, and owns nothing. Waits go
//! straight through `hw::wait::{until, bit}` with a [`Wait`](crate::error::Wait)
//! label and a [`Bound`](hw::Bound) from [`Timeouts`].

use core::time::Duration;

use hw::mmio::Access;
use hw::{Mmio, Reg, Sleep};

use crate::ctrl::{Retries, Timeouts};
use crate::regs::STATUS;

/// The borrowed environment a component method runs in.
pub struct Hw<'a, H: ?Sized, M> {
    /// The caller's clock, sleep and diagnostics.
    pub hal: &'a H,
    /// BAR0.
    pub regs: &'a M,
    /// The ICH flash register window, if this part has one and the caller
    /// mapped it (`hw->flash_address`). `None` on 82571-class parts and on
    /// SPT+ where the flash registers live inside BAR0.
    pub flash: Option<&'a M>,
    /// Wait bounds and fixed delays.
    pub t: &'a Timeouts,
    /// Retry counts.
    pub retries: &'a Retries,
}

/// `e1e_flush()` on a bare register block: a `STATUS` read that forces
/// posted writes out.
#[inline(always)]
pub fn flush<M: Mmio>(regs: &M) {
    let _ = regs.read(STATUS);
}

impl<H: ?Sized, M> Clone for Hw<'_, H, M> {
    fn clone(&self) -> Self {
        *self
    }
}
impl<H: ?Sized, M> Copy for Hw<'_, H, M> {}

impl<'a, H: ?Sized, M: Mmio> Hw<'a, H, M> {
    /// Bundle the borrows.
    #[inline(always)]
    pub fn new(
        hal: &'a H,
        regs: &'a M,
        flash: Option<&'a M>,
        t: &'a Timeouts,
        retries: &'a Retries,
    ) -> Self {
        Self {
            hal,
            regs,
            flash,
            t,
            retries,
        }
    }

    /// `er32(reg)`.
    #[inline(always)]
    pub fn read<T: Access>(&self, reg: Reg<T>) -> T {
        self.regs.read(reg)
    }
    /// `ew32(reg, v)`.
    #[inline(always)]
    pub fn write<T: Access>(&self, reg: Reg<T>, v: T) {
        self.regs.write(reg, v);
    }
    /// Read-modify-write.
    #[inline(always)]
    pub fn modify<T: Access>(&self, reg: Reg<T>, f: impl FnOnce(T) -> T) {
        self.regs.modify(reg, f);
    }
    /// `e1e_flush()`: a `STATUS` read that forces posted writes out.
    #[inline(always)]
    pub fn flush(&self) {
        flush(self.regs);
    }
    /// Does `STATUS` read all ones (the device has left the bus)?
    #[inline]
    pub fn is_gone(&self) -> bool {
        self.regs.read(STATUS).0 == u32::MAX
    }
}

impl<H: Sleep + ?Sized, M> Hw<'_, H, M> {
    /// `Sleep::sleep`.
    #[inline]
    pub async fn sleep(&self, d: Duration) {
        self.hal.sleep(d).await;
    }
}
