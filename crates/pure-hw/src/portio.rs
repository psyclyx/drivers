//! Port-mapped I/O: the x86 `in`/`out` instruction space.
//!
//! Some devices live in a second address space that is not memory: the
//! 8250 UART at `0x3f8`, the i8042 at `0x60`/`0x64`, the RTC at `0x70`,
//! the PIT at `0x40`, an IPMI KCS interface at `0xca2`. On x86 they are
//! reached with `in`/`out`; on other machines the very same silicon sits
//! behind a memory window (an 8250 on an SoC bus, a KCS interface in a
//! PCI BAR). A driver for such a device should not know which.
//!
//! [`PortIo`] is the caller-side effect for the port space, with the same
//! contract as [`Mmio`]: every method is one access of its width, never
//! merged, split or reordered relative to another on the same value.
//! [`PortWindow`] lays a run of ports over the [`Mmio`] trait, so a driver
//! written over `M: Mmio` with byte offsets (register `n` at `base +
//! (n << regshift)`) runs unchanged over a memory window or over ports.
//! The driver stays generic over `Mmio`; only the caller chooses
//! `PortWindow<X86PortIo>` or a `VolatileMmio`.
//!
//! Port numbers are 16 bits (the x86 address space has 65536 ports). A
//! window whose `base + offset` would leave it is a caller error, checked
//! in debug builds.

use crate::mmio::Mmio;

/// The I/O port space. Implemented by the caller (`in`/`out` on x86, a
/// hypercall, a simulator).
///
/// Every method must compile to the single port access of the right width
/// in the caller's implementation; drivers rely on accesses not being
/// merged, split or reordered relative to each other.
pub trait PortIo {
    /// Read a byte from `port` (`inb`).
    fn inb(&self, port: u16) -> u8;
    /// Write a byte to `port` (`outb`).
    fn outb(&self, port: u16, value: u8);
    /// Read a 16-bit word from `port` (`inw`).
    fn inw(&self, port: u16) -> u16;
    /// Write a 16-bit word to `port` (`outw`).
    fn outw(&self, port: u16, value: u16);
    /// Read a 32-bit dword from `port` (`inl`).
    fn inl(&self, port: u16) -> u32;
    /// Write a 32-bit dword to `port` (`outl`).
    fn outl(&self, port: u16, value: u32);

    /// The ports from `base` upwards as an [`Mmio`] region.
    #[inline(always)]
    fn window(&self, base: u16) -> PortWindow<&Self> {
        PortWindow::new(self, base)
    }
}

impl<P: PortIo + ?Sized> PortIo for &P {
    #[inline(always)]
    fn inb(&self, port: u16) -> u8 {
        (**self).inb(port)
    }
    #[inline(always)]
    fn outb(&self, port: u16, value: u8) {
        (**self).outb(port, value);
    }
    #[inline(always)]
    fn inw(&self, port: u16) -> u16 {
        (**self).inw(port)
    }
    #[inline(always)]
    fn outw(&self, port: u16, value: u16) {
        (**self).outw(port, value);
    }
    #[inline(always)]
    fn inl(&self, port: u16) -> u32 {
        (**self).inl(port)
    }
    #[inline(always)]
    fn outl(&self, port: u16, value: u32) {
        (**self).outl(port, value);
    }
}

/// A run of I/O ports starting at `base`, viewed as an [`Mmio`] region:
/// byte offset `n` of the region is port `base + n`.
///
/// `PortWindow<&P>` borrows; `PortWindow<P>` owns. Both are the port
/// accessor plus one `u16`, and with a constant base every access folds
/// into a `dx` immediate.
///
/// ```
/// use pure_hw::portio::{PortIo, PortWindow};
/// use pure_hw::{Mmio, Reg};
///
/// /// 8250 Transmit Holding Register, byte 0 of the block.
/// const THR: Reg<u8> = Reg::new(0);
///
/// fn hello<M: Mmio>(uart: &M) {
///     uart.write(THR, b'h');
/// }
///
/// // A fake port space: the test's own, not a driver's.
/// struct Ports(core::cell::Cell<(u16, u8)>);
/// impl PortIo for Ports {
///     fn inb(&self, _: u16) -> u8 { 0 }
///     fn outb(&self, port: u16, v: u8) { self.0.set((port, v)); }
///     fn inw(&self, _: u16) -> u16 { 0 }
///     fn outw(&self, _: u16, _: u16) {}
///     fn inl(&self, _: u16) -> u32 { 0 }
///     fn outl(&self, _: u16, _: u32) {}
/// }
/// let ports = Ports(core::cell::Cell::new((0, 0)));
/// hello(&PortWindow::new(&ports, 0x3f8));
/// assert_eq!(ports.0.get(), (0x3f8, b'h'));
/// ```
#[derive(Debug, Clone, Copy)]
pub struct PortWindow<P> {
    io: P,
    base: u16,
}

impl<P: PortIo> PortWindow<P> {
    /// The ports from `base` upwards.
    #[inline(always)]
    pub const fn new(io: P, base: u16) -> Self {
        Self { io, base }
    }

    /// First port of the window.
    #[inline(always)]
    #[must_use]
    pub const fn base(&self) -> u16 {
        self.base
    }

    /// The port space behind the window.
    #[inline(always)]
    pub const fn io(&self) -> &P {
        &self.io
    }

    /// The port `offset` bytes into the window. Leaving the 16-bit port
    /// space is a caller error, caught in debug builds and wrapped in
    /// release (a wrapped port is as wrong as any other out-of-range
    /// access the caller could make).
    #[inline(always)]
    #[must_use]
    pub const fn port(&self, offset: usize) -> u16 {
        debug_assert!(
            offset <= (u16::MAX - self.base) as usize,
            "port window offset leaves the I/O space"
        );
        self.base.wrapping_add(offset as u16)
    }
}

impl<P: PortIo> Mmio for PortWindow<P> {
    #[inline(always)]
    fn read32(&self, offset: usize) -> u32 {
        self.io.inl(self.port(offset))
    }
    #[inline(always)]
    fn write32(&self, offset: usize, value: u32) {
        self.io.outl(self.port(offset), value);
    }
    #[inline(always)]
    fn read16(&self, offset: usize) -> u16 {
        self.io.inw(self.port(offset))
    }
    #[inline(always)]
    fn write16(&self, offset: usize, value: u16) {
        self.io.outw(self.port(offset), value);
    }
    #[inline(always)]
    fn read8(&self, offset: usize) -> u8 {
        self.io.inb(self.port(offset))
    }
    #[inline(always)]
    fn write8(&self, offset: usize, value: u8) {
        self.io.outb(self.port(offset), value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mmio::Reg;
    use core::cell::Cell;
    use std::vec::Vec;

    /// 65536 ports as bytes; wider accesses are little-endian over
    /// consecutive ports (what an `ArrayMmio`-style fake should do).
    struct Ports {
        bytes: Vec<Cell<u8>>,
        log: Cell<usize>,
    }

    impl Ports {
        fn new() -> Self {
            Self {
                bytes: (0..0x10000).map(|_| Cell::new(0)).collect(),
                log: Cell::new(0),
            }
        }
        fn get(&self, port: u16, n: usize) -> u64 {
            let mut v = 0u64;
            for i in 0..n {
                v |= u64::from(self.bytes[usize::from(port) + i].get()) << (8 * i);
            }
            v
        }
        fn set(&self, port: u16, n: usize, v: u64) {
            self.log.set(self.log.get() + 1);
            for i in 0..n {
                self.bytes[usize::from(port) + i].set((v >> (8 * i)) as u8);
            }
        }
    }

    impl PortIo for Ports {
        fn inb(&self, port: u16) -> u8 {
            self.get(port, 1) as u8
        }
        fn outb(&self, port: u16, value: u8) {
            self.set(port, 1, value.into());
        }
        fn inw(&self, port: u16) -> u16 {
            self.get(port, 2) as u16
        }
        fn outw(&self, port: u16, value: u16) {
            self.set(port, 2, value.into());
        }
        fn inl(&self, port: u16) -> u32 {
            self.get(port, 4) as u32
        }
        fn outl(&self, port: u16, value: u32) {
            self.set(port, 4, value.into());
        }
    }

    #[test]
    fn window_offsets_are_ports() {
        let p = Ports::new();
        let w = PortWindow::new(&p, 0x3f8);
        assert_eq!(w.base(), 0x3f8);
        w.write8(0, 0xaa);
        w.write8(3, 0x03);
        assert_eq!(p.inb(0x3f8), 0xaa);
        assert_eq!(p.inb(0x3fb), 0x03);
        assert_eq!(w.read8(3), 0x03);
        w.write16(4, 0xbeef);
        assert_eq!(p.inw(0x3fc), 0xbeef);
        assert_eq!(w.read16(4), 0xbeef);
        let w2 = p.window(0xcf8);
        w2.write32(0, 0x8000_0010);
        assert_eq!(p.inl(0xcf8), 0x8000_0010);
        assert_eq!(w2.read32(0), 0x8000_0010);
        // 64-bit falls back to two dwords, low first, like `Mmio`'s default.
        w2.write64(0, 0x0102_0304_0506_0708);
        assert_eq!(p.inl(0xcf8), 0x0506_0708);
        assert_eq!(p.inl(0xcfc), 0x0102_0304);
        assert_eq!(w2.read64(0), 0x0102_0304_0506_0708);
        assert_eq!(w2.port(4), 0xcfc);
        let _io: &Ports = w2.io();
    }

    #[test]
    fn typed_registers_and_borrowed_windows_work() {
        const DATA: Reg<u8> = Reg::new(0);
        const CMD: Reg<u8> = Reg::new(4);
        let p = Ports::new();
        let r: &Ports = &p;
        let w = PortWindow::new(r, 0x60);
        w.write(CMD, 0xaa);
        w.write(DATA, 0x55);
        assert_eq!(p.inb(0x64), 0xaa);
        assert_eq!(p.inb(0x60), 0x55);
        assert_eq!(w.read(CMD), 0xaa);
        assert_eq!(p.log.get(), 2);
        // `Window` over a `PortWindow` composes: offsets add.
        let sub = w.window(4);
        assert_eq!(sub.read8(0), 0xaa);
    }
}
