//! Compile-time checks for tests, and the `Sync` stand-ins they need.
//!
//! D5.4: a driver's control futures are `Send` whenever the caller's
//! register, memory and `Hal` types are. A test checks that by building
//! each future over `Sync` stand-ins and calling [`assert_send`] on it
//! (never polling it). [`ArrayMmio`](crate::ArrayMmio) will not do for
//! this: it is `Cell`-based, so a future holding `&ArrayMmio` across a
//! sleep is not `Send`. [`ZeroMmio`] is the `Sync` register block for it
//! and [`ZeroConfig`] the `Sync` configuration space;
//! [`HostDma`](crate::dma::HostDma) over a `Vec` or an array and
//! [`NopHal`](crate::NopHal) are already `Sync`.
//!
//! ```
//! use hw::testing::{ZeroMmio, assert_send};
//! use hw::{Diag, Mmio, NopHal, Sleep};
//!
//! /// A driver's control path, generic over the caller's types.
//! async fn reset<M: Mmio, H: Sleep + Diag>(regs: &M, hal: &H) {
//!     regs.write32(0x14, 0);
//!     hal.sleep(core::time::Duration::from_millis(1)).await;
//!     let _ = regs.read32(0x1c);
//! }
//!
//! let hal = NopHal::new();
//! let regs = ZeroMmio;
//! let fut = reset(&regs, &hal);
//! assert_send(&fut);                       // compiles: every borrow is `Sync`
//! # let _ = size_of_val(&fut);              // README: record the size too
//! ```

use crate::mmio::Mmio;
use crate::pci::PciConfig;

/// Fails to compile unless `T` is `Send`.
///
/// A driver's tests call it on its main control futures, instantiated over
/// [`NopHal`](crate::NopHal), [`ZeroMmio`] and [`HostDma`](crate::dma::HostDma), so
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

/// Configuration space that reads zero and ignores writes: zero-sized,
/// `Copy`, `Send` and `Sync`.
///
/// The [`ZeroMmio`] of [`PciConfig`]: for [`assert_send`] tests of control
/// futures that borrow a function's configuration space (`init_pci`, a
/// PCIe link wait), which a `Cell`-backed test space would make `!Send`.
///
/// ```
/// use hw::PciConfig;
/// use hw::testing::{ZeroConfig, assert_sync};
///
/// ZeroConfig.write32(0x04, 0x6);
/// assert_eq!(ZeroConfig.read16(0x04), 0);
/// assert_sync(&ZeroConfig);
/// ```
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct ZeroConfig;

impl PciConfig for ZeroConfig {
    #[inline(always)]
    fn read32(&self, _: u16) -> u32 {
        0
    }
    #[inline(always)]
    fn write32(&self, _: u16, _: u32) {}
}

/// A register block that reads the words in a fixed table (zero
/// elsewhere) and ignores writes: `Copy`, `Send` and `Sync`.
///
/// [`ZeroMmio`] for a driver whose attach checks an identification
/// register (a DesignWare `IC_COMP_TYPE`, a magic value) before it will
/// build the value whose futures a [`assert_send`] test needs. Each entry
/// is a 32-bit word at a 4-byte-aligned offset; narrower reads take their
/// bytes from the word containing them, a 64-bit read two words.
///
/// ```
/// use hw::Mmio;
/// use hw::testing::{PresetMmio, assert_sync};
///
/// let regs = PresetMmio(&[(0xfc, 0x4457_0140)]);
/// assert_eq!(regs.read32(0xfc), 0x4457_0140);
/// assert_eq!(regs.read16(0xfe), 0x4457);
/// assert_eq!(regs.read32(0xf8), 0);
/// regs.write32(0xfc, 0);
/// assert_eq!(regs.read32(0xfc), 0x4457_0140);
/// assert_sync(&regs);
/// ```
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PresetMmio<'a>(pub &'a [(usize, u32)]);

impl PresetMmio<'_> {
    #[inline]
    fn word(&self, offset: usize) -> u32 {
        let at = offset & !3;
        self.0
            .iter()
            .find(|&&(o, _)| o == at)
            .map_or(0, |&(_, v)| v)
    }
}

impl Mmio for PresetMmio<'_> {
    #[inline]
    fn read32(&self, offset: usize) -> u32 {
        self.word(offset)
    }
    #[inline(always)]
    fn write32(&self, _: usize, _: u32) {}
    #[inline]
    fn read16(&self, offset: usize) -> u16 {
        (self.word(offset) >> (8 * (offset & 2))) as u16
    }
    #[inline(always)]
    fn write16(&self, _: usize, _: u16) {}
    #[inline]
    fn read8(&self, offset: usize) -> u8 {
        (self.word(offset) >> (8 * (offset & 3))) as u8
    }
    #[inline(always)]
    fn write8(&self, _: usize, _: u8) {}
    #[inline]
    fn read64(&self, offset: usize) -> u64 {
        u64::from(self.word(offset)) | (u64::from(self.word(offset + 4)) << 32)
    }
    #[inline(always)]
    fn write64(&self, _: usize, _: u64) {}
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::hal::{Diag, NopHal, Sleep};

    async fn touch<M: Mmio, H: Sleep + Diag>(m: &M, hal: &H) -> u32 {
        m.write32(0, 1);
        hal.sleep(core::time::Duration::ZERO).await;
        m.read32(0) + u32::from(m.read16(4)) + u32::from(m.read8(6)) + m.read64(8) as u32
    }

    #[test]
    fn zero_mmio_futures_are_send() {
        let hal = NopHal::new();
        assert_sync(&ZeroConfig);
        let fut = touch(&ZeroMmio, &hal);
        assert_send(&fut);
        assert_sync(&hal);
        assert_eq!(crate::hal::block_on(fut, || {}), 0);
        ZeroMmio.write16(0, 1);
        ZeroMmio.write8(0, 1);
        ZeroMmio.write64(0, 1);
        assert_eq!(size_of::<ZeroMmio>(), 0);
    }

    #[test]
    fn preset_mmio_reads_its_table() {
        let m = PresetMmio(&[(0, 0x1122_3344), (4, 0x5566_7788)]);
        assert_eq!(m.read64(0), 0x5566_7788_1122_3344);
        assert_eq!(m.read8(1), 0x33);
        assert_eq!(m.read8(7), 0x55);
        assert_eq!(m.read16(4), 0x7788);
        assert_eq!(m.read32(8), 0);
        m.write16(0, 1);
        m.write8(0, 1);
        m.write64(0, 1);
        assert_eq!(m.read32(0), 0x1122_3344);
        let hal = NopHal::new();
        let fut = touch(&m, &hal);
        assert_send(&fut);
    }
}
