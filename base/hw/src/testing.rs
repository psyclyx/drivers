//! Compile-time checks for tests, and the `Sync` stand-ins they need.
//!
//! D5.4: a driver's control futures are `Send` whenever the caller's
//! register, memory and `Hal` types are. A test checks that by building
//! each future over `Sync` stand-ins and calling [`assert_send`] on it
//! (never polling it). [`ArrayMmio`](crate::ArrayMmio) will not do for
//! this: it is `Cell`-based, so a future holding `&ArrayMmio` across a
//! sleep is not `Send`. [`ZeroMmio`] is the `Sync` register block for it;
//! [`HostDma`](crate::dma::HostDma) over a `Vec` or an array is already
//! `Sync`, and [`SendHal`] names the matching [`NopHal`].
//!
//! ```
//! use hw::dma::HostDma;
//! use hw::testing::{SendHal, ZeroMmio, assert_send};
//! use hw::{Mmio, Sleep, Diag};
//!
//! /// A driver's control path, generic over the caller's types.
//! async fn reset<M: Mmio, H: Sleep + Diag>(regs: &M, hal: &H) {
//!     regs.write32(0x14, 0);
//!     hal.sleep(core::time::Duration::from_millis(1)).await;
//!     let _ = regs.read32(0x1c);
//! }
//!
//! let hal = SendHal::<HostDma<[u8; 64]>>::new();
//! let regs = ZeroMmio;
//! let fut = reset(&regs, &hal);
//! assert_send(&fut);                       // compiles: every borrow is `Sync`
//! # let _ = size_of_val(&fut);              // README: record the size too
//! ```

use crate::hal::NopHal;
use crate::mmio::Mmio;

/// Fails to compile unless `T` is `Send`.
///
/// A driver's tests call it on its main control futures, instantiated over
/// [`SendHal`], [`ZeroMmio`] and [`HostDma`](crate::dma::HostDma), so
/// "driver types are `Send` iff the caller's are" is checked rather than
/// claimed:
///
/// ```
/// use hw::testing::assert_send;
///
/// async fn bring_up() {}
/// let fut = bring_up();
/// assert_send(&fut);
/// ```
#[inline(always)]
pub const fn assert_send<T: Send + ?Sized>(_: &T) {}

/// Fails to compile unless `T` is `Sync`.
#[inline(always)]
pub const fn assert_sync<T: Sync + ?Sized>(_: &T) {}

/// A register block that reads zero and ignores writes: zero-sized,
/// `Copy`, `Send` and `Sync`.
///
/// For [`assert_send`] tests, which build futures and never poll them, so
/// the values read do not matter (a test that runs the driver uses a model
/// or [`ArrayMmio`](crate::ArrayMmio)). It stands where `hal-baremetal`'s
/// `VolatileMmio` stands in a kernel; both are `Sync`, so a future holding
/// `&M` across a sleep is `Send`.
///
/// ```
/// use hw::{Mmio, Reg, testing::{ZeroMmio, assert_sync}};
///
/// const CSTS: Reg<u32> = Reg::new(0x1c);
/// let regs = ZeroMmio;
/// regs.write(CSTS, 1);
/// assert_eq!(regs.read(CSTS), 0);
/// assert_sync(&regs);
/// ```
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ZeroMmio;

impl Mmio for ZeroMmio {
    #[inline(always)]
    fn read32(&self, _: usize) -> u32 {
        0
    }
    #[inline(always)]
    fn write32(&self, _: usize, _: u32) {}
    #[inline(always)]
    fn read16(&self, _: usize) -> u16 {
        0
    }
    #[inline(always)]
    fn write16(&self, _: usize, _: u16) {}
    #[inline(always)]
    fn read8(&self, _: usize) -> u8 {
        0
    }
    #[inline(always)]
    fn write8(&self, _: usize, _: u8) {}
    #[inline(always)]
    fn read64(&self, _: usize) -> u64 {
        0
    }
    #[inline(always)]
    fn write64(&self, _: usize, _: u64) {}
}

/// The [`NopHal`] an [`assert_send`] test uses: registers are
/// [`ZeroMmio`], buffers are `D` (typically
/// [`HostDma<Vec<u8>>`](crate::dma::HostDma)). `NopHal` holds no data, so
/// it is `Send` and `Sync` for any `M` and `D`; this alias only saves
/// naming `ZeroMmio` twice while `Hal` still has associated types.
pub type SendHal<D> = NopHal<ZeroMmio, D>;

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dma::HostDma;
    use crate::hal::{Diag, Sleep};
    use std::vec::Vec;

    async fn touch<M: Mmio, H: Sleep + Diag>(m: &M, hal: &H) -> u32 {
        m.write32(0, 1);
        hal.sleep(core::time::Duration::ZERO).await;
        m.read32(0) + u32::from(m.read16(4)) + u32::from(m.read8(6)) + m.read64(8) as u32
    }

    #[test]
    fn zero_mmio_futures_are_send() {
        let hal = SendHal::<HostDma<Vec<u8>>>::new();
        let fut = touch(&ZeroMmio, &hal);
        assert_send(&fut);
        assert_sync(&hal);
        assert_eq!(crate::hal::block_on(fut, || {}), 0);
        ZeroMmio.write16(0, 1);
        ZeroMmio.write8(0, 1);
        ZeroMmio.write64(0, 1);
        assert_eq!(size_of::<ZeroMmio>(), 0);
    }
}
