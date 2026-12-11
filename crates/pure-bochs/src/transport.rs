//! The two register interfaces to one DISPI device, behind [`Transport`].
//!
//! Linux's `bochs_uses_mmio()` picks between them per access: the MMIO
//! BAR when the PCI function has one (QEMU's `VGA` since 2.x,
//! `secondary-vga`, `bochs-display`), otherwise the legacy I/O ports of
//! `-vga std` on old machine types and real Bochs. Here the choice is a
//! type: [`MmioTransport`] over BAR2, [`PortTransport`] over the I/O port
//! space; the [`Controller`](crate::Controller) is generic over it and
//! does not know which it has.

use pure_hw::Mmio;

use crate::regs::{
    PCI_VGA_EDID_SIZE, PCI_VGA_QEXT_OFFSET, VBE_DISPI_IOPORT_DATA, VBE_DISPI_IOPORT_INDEX,
    VGA_PORT_FIRST, VGA_PORT_LAST, dispi_offset, vga_offset,
};

/// Plain register accesses to a DISPI device. Every method is one access
/// (or, for [`PortTransport::dispi_read`], Linux's index-then-data pair).
pub trait Transport {
    /// `bochs_dispi_read()`.
    fn dispi_read(&self, index: u16) -> u16;
    /// `bochs_dispi_write()`.
    fn dispi_write(&self, index: u16, value: u16);
    /// `bochs_vga_readb()`: a VGA port in `0x3c0..=0x3df`; `0xff` outside.
    fn vga_read8(&self, port: u16) -> u8;
    /// `bochs_vga_writeb()`: a VGA port in `0x3c0..=0x3df`; ignored
    /// outside.
    fn vga_write8(&self, port: u16, value: u8);
    /// Byte `offset` of the EDID window (`readb(mmio + offset)`); `None`
    /// on an interface without one (the I/O ports) or past `0x400`.
    fn edid_read8(&self, offset: usize) -> Option<u8>;
    /// A 32-bit QEMU extended register (`readl(mmio + 0x600 + offset)`);
    /// `None` without the MMIO BAR.
    fn qext_read32(&self, offset: usize) -> Option<u32>;
    /// Write a QEMU extended register; `false` (nothing written) without
    /// the MMIO BAR.
    fn qext_write32(&self, offset: usize, value: u32) -> bool;
    /// Does this interface reach the MMIO BAR (EDID, extended registers)?
    fn has_mmio(&self) -> bool;
}

/// The DISPI device through its MMIO BAR (`bochs->mmio`): EDID at 0,
/// VGA ports at `0x400`, DISPI words at `0x500`, QEMU extensions at
/// `0x600`.
#[derive(Debug, Clone, Copy)]
pub struct MmioTransport<M> {
    bar: M,
}

impl<M: Mmio> MmioTransport<M> {
    /// Wrap the BAR.
    pub const fn new(bar: M) -> Self {
        Self { bar }
    }
    /// The BAR.
    pub const fn mmio(&self) -> &M {
        &self.bar
    }
}

impl<M: Mmio> Transport for MmioTransport<M> {
    #[inline]
    fn dispi_read(&self, index: u16) -> u16 {
        self.bar.read16(dispi_offset(index))
    }
    #[inline]
    fn dispi_write(&self, index: u16, value: u16) {
        self.bar.write16(dispi_offset(index), value);
    }
    #[inline]
    fn vga_read8(&self, port: u16) -> u8 {
        match vga_offset(port) {
            Some(o) => self.bar.read8(o),
            None => 0xff,
        }
    }
    #[inline]
    fn vga_write8(&self, port: u16, value: u8) {
        if let Some(o) = vga_offset(port) {
            self.bar.write8(o, value);
        }
    }
    #[inline]
    fn edid_read8(&self, offset: usize) -> Option<u8> {
        (offset < PCI_VGA_EDID_SIZE).then(|| self.bar.read8(offset))
    }
    #[inline]
    fn qext_read32(&self, offset: usize) -> Option<u32> {
        Some(self.bar.read32(PCI_VGA_QEXT_OFFSET + offset))
    }
    #[inline]
    fn qext_write32(&self, offset: usize, value: u32) -> bool {
        self.bar.write32(PCI_VGA_QEXT_OFFSET + offset, value);
        true
    }
    #[inline]
    fn has_mmio(&self) -> bool {
        true
    }
}

/// The DISPI device through legacy I/O ports (`bochs->ioports`):
/// `outw(index, 0x1ce); inw/outw(0x1cf)` and the VGA ports themselves.
///
/// `M` is the I/O port space seen as a register region whose offset *is*
/// the port number: `pure_hw::PortWindow::new(ports, 0)`. No EDID and no
/// QEMU extensions over ports.
#[derive(Debug, Clone, Copy)]
pub struct PortTransport<M> {
    io: M,
}

impl<M: Mmio> PortTransport<M> {
    /// Wrap the port space.
    pub const fn new(io: M) -> Self {
        Self { io }
    }
    /// The port space.
    pub const fn io(&self) -> &M {
        &self.io
    }
}

impl<M: Mmio> Transport for PortTransport<M> {
    #[inline]
    fn dispi_read(&self, index: u16) -> u16 {
        self.io.write16(usize::from(VBE_DISPI_IOPORT_INDEX), index);
        self.io.read16(usize::from(VBE_DISPI_IOPORT_DATA))
    }
    #[inline]
    fn dispi_write(&self, index: u16, value: u16) {
        self.io.write16(usize::from(VBE_DISPI_IOPORT_INDEX), index);
        self.io.write16(usize::from(VBE_DISPI_IOPORT_DATA), value);
    }
    #[inline]
    fn vga_read8(&self, port: u16) -> u8 {
        if !(VGA_PORT_FIRST..=VGA_PORT_LAST).contains(&port) {
            return 0xff;
        }
        self.io.read8(usize::from(port))
    }
    #[inline]
    fn vga_write8(&self, port: u16, value: u8) {
        if (VGA_PORT_FIRST..=VGA_PORT_LAST).contains(&port) {
            self.io.write8(usize::from(port), value);
        }
    }
    #[inline]
    fn edid_read8(&self, _offset: usize) -> Option<u8> {
        None
    }
    #[inline]
    fn qext_read32(&self, _offset: usize) -> Option<u32> {
        None
    }
    #[inline]
    fn qext_write32(&self, _offset: usize, _value: u32) -> bool {
        false
    }
    #[inline]
    fn has_mmio(&self) -> bool {
        false
    }
}
