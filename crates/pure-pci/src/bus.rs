//! The bus-level view of configuration space: a [`Bdf`] names a function,
//! a [`ConfigSpace`] reaches every function's registers (the host
//! bridge's mechanism: ECAM, port `0xCF8`, a hypercall), and
//! [`FunctionConfig`] binds one to a `Bdf` as the per-function
//! [`PciConfig`] every driver in this workspace is written against.
//! [`Ecam`] is the one mechanism this crate can implement itself: PCIe
//! Enhanced Configuration Access, configuration space flat in an
//! [`Mmio`] region at `bus << 20 | dev << 15 | fn << 12`.

use pure_hw::{Mmio, PciConfig};

use crate::regs::PCI_ERROR_RESPONSE;

/// Bus, device, function: the routing id of one function.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord, Default)]
pub struct Bdf {
    /// Bus number.
    pub bus: u8,
    /// Device (slot) number, 0..32.
    pub dev: u8,
    /// Function number, 0..8.
    pub func: u8,
}

impl Bdf {
    /// From the three fields (`dev` and `func` are masked to their widths).
    #[must_use]
    pub const fn new(bus: u8, dev: u8, func: u8) -> Self {
        Self {
            bus,
            dev: dev & 0x1f,
            func: func & 7,
        }
    }
    /// From a bus number and `PCI_DEVFN`.
    #[must_use]
    pub const fn from_devfn(bus: u8, devfn: u8) -> Self {
        Self {
            bus,
            dev: devfn >> 3,
            func: devfn & 7,
        }
    }
    /// From the 16-bit routing id (`bus << 8 | devfn`), as AER and DPC
    /// report error sources.
    #[must_use]
    pub const fn from_rid(rid: u16) -> Self {
        Self::from_devfn((rid >> 8) as u8, rid as u8)
    }
    /// `PCI_DEVFN(dev, func)`.
    #[must_use]
    pub const fn devfn(self) -> u8 {
        (self.dev << 3) | self.func
    }
    /// The 16-bit routing id (`pci_dev_id()`).
    #[must_use]
    pub const fn rid(self) -> u16 {
        ((self.bus as u16) << 8) | self.devfn() as u16
    }
    /// Byte offset of this function's 4 KiB block in an ECAM region.
    #[must_use]
    pub const fn ecam_offset(self) -> usize {
        ((self.bus as usize) << 20) | ((self.dev as usize) << 15) | ((self.func as usize) << 12)
    }
    /// The same device's function `func`.
    #[must_use]
    pub const fn with_func(self, func: u8) -> Self {
        Self::new(self.bus, self.dev, func)
    }
}

impl core::fmt::Display for Bdf {
    /// `bb:dd.f`, as `lspci` prints it.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:02x}:{:02x}.{}", self.bus, self.dev, self.func)
    }
}

/// Configuration space of a whole bus hierarchy, offered by the caller.
///
/// The narrow defaults are read-modify-write over dwords, correct on any
/// mechanism; a caller with native narrow access (ECAM) overrides them.
/// A read of a function that is not there returns all ones
/// (`PCI_ERROR_RESPONSE`); writes to it are dropped.
pub trait ConfigSpace {
    /// Read a naturally aligned 32-bit register of `bdf`.
    fn read32(&self, bdf: Bdf, offset: u16) -> u32;
    /// Write a naturally aligned 32-bit register of `bdf`.
    fn write32(&self, bdf: Bdf, offset: u16, value: u32);

    /// Read a 16-bit register.
    #[inline]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        let shift = (offset & 2) * 8;
        (self.read32(bdf, offset & !3) >> shift) as u16
    }
    /// Read an 8-bit register.
    #[inline]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        let shift = (offset & 3) * 8;
        (self.read32(bdf, offset & !3) >> shift) as u8
    }
    /// Write a 16-bit register.
    #[inline]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        let shift = (offset & 2) * 8;
        let aligned = offset & !3;
        let old = self.read32(bdf, aligned);
        let new = (old & !(0xffff << shift)) | (u32::from(value) << shift);
        self.write32(bdf, aligned, new);
    }
    /// Write an 8-bit register.
    #[inline]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        let shift = (offset & 3) * 8;
        let aligned = offset & !3;
        let old = self.read32(bdf, aligned);
        let new = (old & !(0xff << shift)) | (u32::from(value) << shift);
        self.write32(bdf, aligned, new);
    }
    /// One function's configuration space as a [`PciConfig`].
    #[inline]
    fn function(&self, bdf: Bdf) -> FunctionConfig<'_, Self> {
        FunctionConfig::new(self, bdf)
    }
}

impl<C: ConfigSpace + ?Sized> ConfigSpace for &C {
    #[inline]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        (**self).read32(bdf, offset)
    }
    #[inline]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        (**self).write32(bdf, offset, value);
    }
    #[inline]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        (**self).read16(bdf, offset)
    }
    #[inline]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        (**self).read8(bdf, offset)
    }
    #[inline]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        (**self).write16(bdf, offset, value);
    }
    #[inline]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        (**self).write8(bdf, offset, value);
    }
}

/// A [`ConfigSpace`] bound to one [`Bdf`]: the [`PciConfig`] a driver
/// takes.
#[derive(Debug, Clone, Copy)]
pub struct FunctionConfig<'a, C: ?Sized> {
    cfg: &'a C,
    bdf: Bdf,
}

impl<'a, C: ConfigSpace + ?Sized> FunctionConfig<'a, C> {
    /// The configuration space of `bdf` through `cfg`.
    pub const fn new(cfg: &'a C, bdf: Bdf) -> Self {
        Self { cfg, bdf }
    }
    /// Which function.
    #[must_use]
    pub const fn bdf(&self) -> Bdf {
        self.bdf
    }
    /// The bus-level space.
    #[must_use]
    pub const fn space(&self) -> &'a C {
        self.cfg
    }
}

impl<C: ConfigSpace + ?Sized> PciConfig for FunctionConfig<'_, C> {
    #[inline]
    fn read32(&self, offset: u16) -> u32 {
        self.cfg.read32(self.bdf, offset)
    }
    #[inline]
    fn write32(&self, offset: u16, value: u32) {
        self.cfg.write32(self.bdf, offset, value);
    }
    #[inline]
    fn read16(&self, offset: u16) -> u16 {
        self.cfg.read16(self.bdf, offset)
    }
    #[inline]
    fn read8(&self, offset: u16) -> u8 {
        self.cfg.read8(self.bdf, offset)
    }
    #[inline]
    fn write16(&self, offset: u16, value: u16) {
        self.cfg.write16(self.bdf, offset, value);
    }
    #[inline]
    fn write8(&self, offset: u16, value: u8) {
        self.cfg.write8(self.bdf, offset, value);
    }
}

/// PCIe Enhanced Configuration Access Mechanism over an [`Mmio`] region:
/// 1 MiB per bus, 4 KiB per function. Buses at or beyond `buses` read as
/// all ones and drop writes, as the hardware does for a bus the region
/// does not cover.
#[derive(Debug, Clone, Copy)]
pub struct Ecam<M> {
    mmio: M,
    buses: u16,
}

impl<M: Mmio> Ecam<M> {
    /// An ECAM region covering `buses` buses (its length is `buses << 20`).
    pub const fn new(mmio: M, buses: u16) -> Self {
        Self { mmio, buses }
    }
    /// From the region's byte length (`len >> 20` buses, at most 256).
    pub const fn with_len(mmio: M, len: usize) -> Self {
        let b = len >> 20;
        Self::new(mmio, if b > 256 { 256 } else { b as u16 })
    }
    /// Buses covered; the last is `buses() - 1`.
    #[must_use]
    pub const fn buses(&self) -> u16 {
        self.buses
    }
    /// The highest bus number the region reaches.
    #[must_use]
    pub const fn max_bus(&self) -> u8 {
        if self.buses == 0 {
            0
        } else {
            (self.buses - 1) as u8
        }
    }
    /// The region.
    pub const fn mmio(&self) -> &M {
        &self.mmio
    }
    #[inline(always)]
    fn at(&self, bdf: Bdf, offset: u16) -> Option<usize> {
        if u16::from(bdf.bus) >= self.buses {
            return None;
        }
        Some(bdf.ecam_offset() + usize::from(offset & 0xfff))
    }
}

impl<M: Mmio> ConfigSpace for Ecam<M> {
    #[inline(always)]
    fn read32(&self, bdf: Bdf, offset: u16) -> u32 {
        self.at(bdf, offset & !3)
            .map_or(PCI_ERROR_RESPONSE, |o| self.mmio.read32(o))
    }
    #[inline(always)]
    fn write32(&self, bdf: Bdf, offset: u16, value: u32) {
        if let Some(o) = self.at(bdf, offset & !3) {
            self.mmio.write32(o, value);
        }
    }
    #[inline(always)]
    fn read16(&self, bdf: Bdf, offset: u16) -> u16 {
        self.at(bdf, offset & !1)
            .map_or(u16::MAX, |o| self.mmio.read16(o))
    }
    #[inline(always)]
    fn read8(&self, bdf: Bdf, offset: u16) -> u8 {
        self.at(bdf, offset).map_or(u8::MAX, |o| self.mmio.read8(o))
    }
    #[inline(always)]
    fn write16(&self, bdf: Bdf, offset: u16, value: u16) {
        if let Some(o) = self.at(bdf, offset & !1) {
            self.mmio.write16(o, value);
        }
    }
    #[inline(always)]
    fn write8(&self, bdf: Bdf, offset: u16, value: u8) {
        if let Some(o) = self.at(bdf, offset) {
            self.mmio.write8(o, value);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;
    use pure_hw::pci::PCI_VENDOR_ID;
    use std::collections::BTreeMap;

    /// A sparse byte-addressed region: two buses of ECAM is 2 MiB, too
    /// big for an `ArrayMmio` on a test thread's stack.
    #[derive(Default)]
    struct Sparse(RefCell<BTreeMap<usize, u8>>);
    impl Sparse {
        fn get(&self, o: usize, n: usize) -> u32 {
            let m = self.0.borrow();
            (0..n).fold(0, |v, i| {
                v | u32::from(*m.get(&(o + i)).unwrap_or(&0)) << (8 * i)
            })
        }
        fn put(&self, o: usize, n: usize, v: u32) {
            let mut m = self.0.borrow_mut();
            for i in 0..n {
                m.insert(o + i, (v >> (8 * i)) as u8);
            }
        }
        fn word(&self, o: usize) -> u32 {
            self.get(o, 4)
        }
    }
    impl Mmio for Sparse {
        fn read32(&self, o: usize) -> u32 {
            self.get(o, 4)
        }
        fn write32(&self, o: usize, v: u32) {
            self.put(o, 4, v);
        }
        fn read16(&self, o: usize) -> u16 {
            self.get(o, 2) as u16
        }
        fn write16(&self, o: usize, v: u16) {
            self.put(o, 2, v.into());
        }
        fn read8(&self, o: usize) -> u8 {
            self.get(o, 1) as u8
        }
        fn write8(&self, o: usize, v: u8) {
            self.put(o, 1, v.into());
        }
    }

    #[test]
    fn bdf_arithmetic() {
        let b = Bdf::new(1, 2, 3);
        assert_eq!(b.devfn(), 0x13);
        assert_eq!(b.rid(), 0x0113);
        assert_eq!(Bdf::from_rid(0x0113), b);
        assert_eq!(Bdf::from_devfn(1, 0x13), b);
        assert_eq!(b.ecam_offset(), (1 << 20) | (2 << 15) | (3 << 12));
        assert_eq!(b.with_func(0), Bdf::new(1, 2, 0));
        assert_eq!(std::format!("{b}"), "01:02.3");
        assert_eq!(Bdf::new(0, 0x3f, 9).dev, 0x1f);
    }

    #[test]
    fn ecam_maps_and_bounds() {
        let m = Sparse::default();
        let e = Ecam::with_len(&m, 2 << 20);
        assert_eq!(e.buses(), 2);
        assert_eq!(e.max_bus(), 1);
        let bdf = Bdf::new(1, 3, 1);
        e.write32(bdf, 0x10, 0xdead_beef);
        assert_eq!(m.word(bdf.ecam_offset() + 0x10), 0xdead_beef);
        assert_eq!(e.read16(bdf, 0x12), 0xdead);
        assert_eq!(e.read8(bdf, 0x11), 0xbe);
        e.write8(bdf, 0x11, 0x55);
        e.write16(bdf, 0x12, 0x1234);
        assert_eq!(e.read32(bdf, 0x10), 0x1234_55ef);
        // Beyond the region: all ones, writes dropped.
        let far = Bdf::new(2, 0, 0);
        assert_eq!(e.read32(far, 0), u32::MAX);
        assert_eq!(e.read16(far, 0), u16::MAX);
        assert_eq!(e.read8(far, 0), u8::MAX);
        e.write32(far, 0, 1);
        e.write16(far, 0, 1);
        e.write8(far, 0, 1);
        // The function view.
        let f = e.function(bdf);
        assert_eq!(f.bdf(), bdf);
        assert_eq!(PciConfig::read32(&f, 0x10), 0x1234_55ef);
        PciConfig::write16(&f, PCI_VENDOR_ID, 0x8086);
        assert_eq!(e.read16(bdf, PCI_VENDOR_ID), 0x8086);
        let r: &Ecam<&Sparse> = &e;
        assert_eq!(r.read16(bdf, PCI_VENDOR_ID), 0x8086);
        assert_eq!(Ecam::new(&m, 0).max_bus(), 0);
        assert_eq!(Ecam::with_len(&m, 1 << 30).buses(), 256);
        let _ = e.mmio();
        let _ = f.space();
    }
}
