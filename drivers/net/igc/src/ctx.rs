//! The borrowed context a register-level component method runs in.
//!
//! Linux threads a `struct igc_hw *hw` through every function; it owns the
//! register mapping and all state. Here the state is split into owned
//! components ([`crate::mac::Mac`], [`crate::phy::Phy`],
//! [`crate::nvm::Nvm`], [`Semaphore`]) and the context is three
//! borrows, each the narrowest thing a component needs: something to sleep
//! on and report to (`H: Sleep + Diag`), the register block (`M: Mmio`)
//! and the wait bounds. It is `Copy` and costs nothing. Waits go straight
//! through `hw::wait` with a [`Wait`](crate::Wait) label and a bound from
//! [`Timeouts`].

use core::time::Duration;

use hw::mmio::Access;
use hw::{Diag, Mmio, Reg, Sleep};

use crate::ctrl::Timeouts;
use crate::regs::STATUS;

/// The borrowed context a component method runs in.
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
    /// Does `STATUS` read all ones (`igc_rd32()`'s "PCIe link lost")?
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

/// The `SWSM`/`SW_FW_SYNC` semaphore protocol (`intel-eth`), reporting in
/// this crate's vocabulary. The I225 allows one clear of a stuck `SMBI`
/// (`igc_init_mac_params_base()`: "Allow a single clear of the SW semaphore
/// on I225") and has no `EECD.REQ`/`GNT` grant.
pub type Semaphore = intel_eth::sem::Semaphore<crate::error::Vocab>;
