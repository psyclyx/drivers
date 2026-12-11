//! A register region backed by a plain array of 32-bit words.
//!
//! [`ArrayMmio`] is for benchmarks, unit tests and proof harnesses that
//! want an [`Mmio`] with no device behaviour behind it: every access is a
//! load or store into an inline array, so a driver's data path measured
//! against it shows the driver's own cost and nothing else. It is `no_std`
//! and allocation-free, so a bare-metal or wasm bench can use it too.
//!
//! Interior mutability is unavoidable here because [`Mmio`] methods take
//! `&self` (hardware changes behind the driver's back). `Cell<u32>` is the
//! cheapest form: a `set` is one store, a `get` one load. Drivers themselves
//! never see the `Cell`; they only see the trait.

use core::cell::Cell;

use crate::mmio::Mmio;

/// `WORDS` 32-bit registers, all initially zero.
#[derive(Debug)]
pub struct ArrayMmio<const WORDS: usize> {
    words: [Cell<u32>; WORDS],
}

impl<const WORDS: usize> Default for ArrayMmio<WORDS> {
    fn default() -> Self {
        Self::new()
    }
}

impl<const WORDS: usize> ArrayMmio<WORDS> {
    /// A zeroed region of `WORDS * 4` bytes.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            words: [const { Cell::new(0) }; WORDS],
        }
    }

    /// Length in bytes.
    #[must_use]
    pub const fn len(&self) -> usize {
        WORDS * 4
    }

    /// Is the region zero-length?
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        WORDS == 0
    }

    /// Peek at the word containing byte `offset` without going through the
    /// [`Mmio`] trait (for a test or model asserting on what the driver wrote).
    #[inline(always)]
    #[must_use]
    pub fn word(&self, offset: usize) -> u32 {
        self.words[offset / 4].get()
    }

    /// Set the word containing byte `offset` (for a test or model feeding the
    /// driver a register value).
    #[inline(always)]
    pub fn set_word(&self, offset: usize, value: u32) {
        self.words[offset / 4].set(value);
    }

    #[inline(always)]
    fn shift(offset: usize) -> u32 {
        ((offset & 3) * 8) as u32
    }
}

impl<const WORDS: usize> Mmio for ArrayMmio<WORDS> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        debug_assert_eq!(offset & 3, 0, "unaligned 32-bit MMIO read");
        self.words[offset / 4].get()
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        debug_assert_eq!(offset & 3, 0, "unaligned 32-bit MMIO write");
        self.words[offset / 4].set(value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        debug_assert_eq!(offset & 1, 0, "unaligned 16-bit MMIO read");
        (self.word(offset) >> Self::shift(offset)) as u16
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        debug_assert_eq!(offset & 1, 0, "unaligned 16-bit MMIO write");
        let s = Self::shift(offset);
        let w = self.word(offset) & !(0xffff << s) | (u32::from(value) << s);
        self.set_word(offset, w);
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        (self.word(offset) >> Self::shift(offset)) as u8
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        let s = Self::shift(offset);
        let w = self.word(offset) & !(0xff << s) | (u32::from(value) << s);
        self.set_word(offset, w);
    }
}

/// An [`ArrayMmio`] is also a configuration space of `WORDS * 4` bytes
/// (64 words for a conventional 256-byte space, 1024 for the 4 KiB
/// extended space), so a bench or a proof harness has a
/// [`PciConfig`](crate::pci::PciConfig) with no device behind it. Offsets
/// beyond the array read as all ones (what a bus returns for nothing
/// there) and writes beyond it are dropped.
impl<const WORDS: usize> crate::pci::PciConfig for ArrayMmio<WORDS> {
    #[inline(always)]
    fn read32(&self, offset: u16) -> u32 {
        let i = usize::from(offset) / 4;
        self.words.get(i).map_or(u32::MAX, Cell::get)
    }
    #[inline(always)]
    fn write32(&self, offset: u16, value: u32) {
        let i = usize::from(offset) / 4;
        if let Some(w) = self.words.get(i) {
            w.set(value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    #[test]
    fn is_a_config_space_too() {
        use crate::pci::PciConfig;
        let c = ArrayMmio::<64>::new();
        PciConfig::write32(&c, 0x10, 0xffff_fff0);
        assert_eq!(PciConfig::read32(&c, 0x10), 0xffff_fff0);
        PciConfig::write16(&c, 0x04, 0x0006);
        assert_eq!(PciConfig::read16(&c, 0x04), 6);
        assert_eq!(PciConfig::read8(&c, 0x05), 0);
        // Beyond the end: all ones on read, dropped on write.
        assert_eq!(PciConfig::read32(&c, 0x100), u32::MAX);
        PciConfig::write32(&c, 0x100, 1);
        assert_eq!(PciConfig::read32(&c, 0x100), u32::MAX);
    }

    #[test]
    fn widths_agree() {
        let m = ArrayMmio::<4>::new();
        m.write32(4, 0x1122_3344);
        assert_eq!(m.read32(4), 0x1122_3344);
        assert_eq!(m.read16(4), 0x3344);
        assert_eq!(m.read16(6), 0x1122);
        assert_eq!(m.read8(5), 0x33);
        m.write8(7, 0xaa);
        assert_eq!(m.read32(4), 0xaa22_3344);
        m.write16(4, 0xbeef);
        assert_eq!(m.read32(4), 0xaa22_beef);
        assert_eq!(m.read64(0), 0xaa22_beef_0000_0000);
        m.write64(8, 0x0102_0304_0506_0708);
        assert_eq!(m.read32(8), 0x0506_0708);
        assert_eq!(m.read32(12), 0x0102_0304);
        assert_eq!(m.len(), 16);
    }

    proptest! {
        #[test]
        fn narrow_writes_touch_only_their_bytes(init: u32, b: u8, i in 0usize..4) {
            let m = ArrayMmio::<1>::new();
            m.write32(0, init);
            m.write8(i, b);
            let expect = init.to_le_bytes().iter().enumerate()
                .map(|(k, &v)| if k == i { b } else { v })
                .collect::<Vec<_>>();
            prop_assert_eq!(m.read32(0).to_le_bytes().to_vec(), expect);
        }
    }
}
