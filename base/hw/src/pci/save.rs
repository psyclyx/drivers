//! Type 0 function settings across a power transition.
//!
//! linux: drivers/pci/pci.c pci_save_state, pci_restore_config_space,
//! pci_restore_pcie_state and msi/msi.c __pci_restore_msi_state.
use super::{
    MsiMsg, PCI_CAP_ID_EXP, PCI_CAP_ID_MSI, PCI_CAP_ID_MSIX, PCI_COMMAND, PCI_VENDOR_ID, PciConfig,
    PciKey,
    pcie::{PCI_EXP_DEVCTL, PCI_EXP_DEVCTL2, PCI_EXP_LNKCTL},
};
use crate::{Kind, error::BusError};
const HEADER: u16 = 0x0e;
const BAR0: u16 = 0x10;
const ROM: u16 = 0x30;
const LINE: u16 = 0x3c;
const CACHE: u16 = 0x0c;
const LINK2: u16 = 0x30;
const MASTER_DECODE: u16 = 7;
const INTX_DISABLE: u16 = 1 << 10;

const MSI_ENABLE: u16 = 1;
const MSI_64: u16 = 1 << 7;
const MSI_MASKABLE: u16 = 1 << 8;
const MSI_EXT: u16 = 1 << 9;
const MSI_FIXED: u16 = 0x000e | MSI_64 | MSI_MASKABLE | MSI_EXT;

/// Error while capturing or replaying one function's settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SaveError {
    /// The function no longer responds.
    Gone,
    /// A bridge or other unsupported function type.
    Header,
    /// Truncated, overlapping or invalid capability.
    Capability,
    /// MSI-X is enabled and requires a separately managed table.
    Msix,
    /// Function identity or capability layout changed.
    Changed,
    /// A write failed verification at this byte offset.
    Readback(u16),
}
impl BusError for SaveError {
    #[inline]
    fn bus_kind(&self) -> Kind {
        match self {
            Self::Gone => Kind::Gone,
            Self::Header | Self::Msix => Kind::Unsupported,
            _ => Kind::Device,
        }
    }
}
type Result<T> = core::result::Result<T, SaveError>;
fn present(c: &(impl PciConfig + ?Sized)) -> Result<()> {
    match c.read16(PCI_VENDOR_ID) {
        0 | u16::MAX => Err(SaveError::Gone),
        _ => Ok(()),
    }
}
fn check(c: &(impl PciConfig + ?Sized), off: u16, ok: bool) -> Result<()> {
    if ok {
        return Ok(());
    }
    present(c)?;
    Err(SaveError::Readback(off))
}
// Low-half controls have adjacent W1C status bits. Write the full
// dword with zeros in the upper half even on dword-only adapters.
fn control(c: &(impl PciConfig + ?Sized), off: u16, value: u16) -> Result<()> {
    c.write32(off, u32::from(value));
    check(c, off, c.read16(off) == value)
}

/// An existing conventional MSI setup. The host retains ownership of
/// the interrupt mapping, allocation and masking policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SavedMsi {
    offset: u16,
    flags: u16,
    /// Programmed message, including the optional extended data word.
    pub message: MsiMsg,
    /// Enabled vector count. Zero when disabled.
    pub vectors: u16,
    /// Per-vector mask if implemented.
    pub mask: Option<u32>,
}
fn msi_data(flags: u16) -> u16 {
    if flags & MSI_64 != 0 { 12 } else { 8 }
}
fn msi_bytes(flags: u16) -> u16 {
    msi_data(flags) + if flags & MSI_MASKABLE != 0 { 12 } else { 4 }
}
impl SavedMsi {
    fn read(c: &(impl PciConfig + ?Sized), offset: u16, flags: u16) -> Result<Self> {
        let max = (flags >> 1) & 7;
        let n = (flags >> 4) & 7;
        if max > 5 || n > max {
            return Err(SaveError::Capability);
        }
        let mut address = u64::from(c.read32(offset + 4));
        if flags & MSI_64 != 0 {
            address |= u64::from(c.read32(offset + 8)) << 32;
        }
        let d = offset + msi_data(flags);
        let data = if flags & MSI_EXT != 0 {
            c.read32(d)
        } else {
            u32::from(c.read16(d))
        };
        let mask = (flags & MSI_MASKABLE != 0).then(|| c.read32(d + 4));
        Ok(Self {
            offset,
            flags,
            message: MsiMsg { address, data },
            vectors: if flags & MSI_ENABLE == 0 { 0 } else { 1 << n },
            mask,
        })
    }
    fn set_flags(self, c: &(impl PciConfig + ?Sized), flags: u16) -> Result<()> {
        let off = self.offset + 2;
        c.write16(off, flags);
        check(c, off, c.read16(off) == flags)
    }
    fn restore(self, c: &(impl PciConfig + ?Sized)) -> Result<()> {
        self.set_flags(c, self.flags & !MSI_ENABLE)?;
        c.write32(self.offset + 4, self.message.address as u32);
        if self.flags & MSI_64 != 0 {
            c.write32(self.offset + 8, (self.message.address >> 32) as u32);
        }
        let d = self.offset + msi_data(self.flags);
        if self.flags & MSI_EXT != 0 {
            c.write32(d, self.message.data);
        } else {
            c.write16(d, self.message.data as u16);
        }
        if let Some(mask) = self.mask {
            c.write32(d + 4, mask);
        }
        let programmed = Self::read(c, self.offset, self.flags)?;
        check(c, self.offset, programmed == self)?;
        self.set_flags(c, self.flags)
    }
}
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Express {
    offset: u16,
    flags: u16,
    device: u16,
    link: u16,
    second: Option<(u16, u16)>,
}
impl Express {
    fn read(c: &(impl PciConfig + ?Sized), offset: u16, flags: u16) -> Self {
        let get = |n| c.read16(offset + n);
        Self {
            offset,
            flags,
            // Exclude FLR, retrain and compliance entry requests.
            device: get(PCI_EXP_DEVCTL) & !(1 << 15),
            link: get(PCI_EXP_LNKCTL) & !(1 << 5),
            second: (flags & 15 >= 2).then(|| (get(PCI_EXP_DEVCTL2), get(LINK2) & !0x410)),
        }
    }
    fn restore(self, c: &(impl PciConfig + ?Sized)) -> Result<()> {
        control(c, self.offset + PCI_EXP_DEVCTL, self.device)?;
        control(c, self.offset + PCI_EXP_LNKCTL, self.link)?;
        if let Some((device, link)) = self.second {
            control(c, self.offset + PCI_EXP_DEVCTL2, device)?;
            control(c, self.offset + LINK2, link)?;
        }
        Ok(())
    }
}
fn reserve(used: &mut u64, offset: u16, bytes: u16) -> Result<()> {
    if !(64..256).contains(&offset)
        || !offset.is_multiple_of(4)
        || bytes == 0
        || bytes > 256 - offset
    {
        return Err(SaveError::Capability);
    }
    let covered = ((1u64 << bytes.div_ceil(4)) - 1) << (offset / 4);
    if *used & covered != 0 {
        return Err(SaveError::Capability);
    }
    *used |= covered;
    Ok(())
}
/// Function-side snapshot for a conventional type 0 PCI or PCIe
/// endpoint. Includes the BARs, ROM, interrupt line, cache line size,
/// latency timer, command, conventional MSI and PCIe Device and Link
/// Control words. Extended capabilities, power state, vendor-specific
/// registers and MSI-X tables remain with their respective owners.
///
/// Preserve the same function, IOMMU mappings, interrupt allocation
/// and BAR reservations across restoration. The caller serializes all
/// configuration changes and controls power, link and ASPM policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SavedFunction {
    key: PciKey,
    command: u16,
    bars: [u32; 6],
    rom: u32,
    line: u8,
    cache: u16,
    msi: Option<SavedMsi>,
    express: Option<Express>,
}
impl SavedFunction {
    /// Capture a running endpoint. An enabled MSI-X table requires
    /// its own BAR-aware save protocol and is rejected here.
    #[inline]
    pub fn capture(c: &(impl PciConfig + ?Sized)) -> Result<Self> {
        present(c)?;
        let saved = Self::read(c);
        present(c)?;
        saved
    }
    fn read(c: &(impl PciConfig + ?Sized)) -> Result<Self> {
        if c.read8(HEADER) & 0x7f != 0 {
            return Err(SaveError::Header);
        }
        let key = PciKey::read_from(c);
        let command = c.read16(PCI_COMMAND);
        if command == u16::MAX {
            return Err(SaveError::Gone);
        }
        let mut msi = None;
        let mut express = None;
        let mut used = 0;
        for cap in c.capabilities() {
            let off = u16::from(cap.offset);
            let flags = c.read16(off + 2);
            if flags == u16::MAX
                && matches!(cap.id, PCI_CAP_ID_EXP | PCI_CAP_ID_MSI | PCI_CAP_ID_MSIX)
            {
                return Err(SaveError::Gone);
            }
            match cap.id {
                PCI_CAP_ID_MSI => {
                    if msi.is_some() {
                        return Err(SaveError::Capability);
                    }
                    reserve(&mut used, off, msi_bytes(flags))?;
                    msi = Some(SavedMsi::read(c, off, flags)?);
                }
                PCI_CAP_ID_EXP => {
                    let version = flags & 0xf;
                    if express.is_some() || version == 0 {
                        return Err(SaveError::Capability);
                    }
                    if flags & 0xf0 > 0x10 {
                        return Err(SaveError::Header);
                    }
                    reserve(&mut used, off, if version >= 2 { 0x34 } else { 0x14 })?;
                    express = Some(Express::read(c, off, flags));
                }
                PCI_CAP_ID_MSIX if flags & 0x8000 != 0 => return Err(SaveError::Msix),
                _ => reserve(
                    &mut used,
                    off,
                    if cap.id == PCI_CAP_ID_MSIX { 12 } else { 4 },
                )?,
            }
        }
        Ok(Self {
            key,
            command,
            msi,
            express,
            bars: core::array::from_fn(|i| c.read32(BAR0 + 4 * i as u16)),
            rom: c.read32(ROM),
            line: c.read8(LINE),
            cache: c.read16(CACHE),
        })
    }
    /// Function identity.
    #[inline]
    pub const fn key(&self) -> PciKey {
        self.key
    }
    /// Command word at capture.
    #[inline]
    pub const fn command(&self) -> u16 {
        self.command
    }
    /// One raw BAR dword. High halves occupy their own index.
    #[inline]
    pub fn bar(&self, index: u8) -> Option<u32> {
        self.bars.get(usize::from(index)).copied()
    }
    /// Programmed conventional MSI settings.
    #[inline]
    pub const fn msi(&self) -> Option<SavedMsi> {
        self.msi
    }
    fn matching(&self, c: &(impl PciConfig + ?Sized)) -> Result<Self> {
        let now = Self::capture(c)?;
        let msi = |m: SavedMsi| (m.offset, m.flags & MSI_FIXED);
        let express = |p: Express| (p.offset, p.flags);
        if self.key != now.key
            || self.msi.map(msi) != now.msi.map(msi)
            || self.express.map(express) != now.express.map(express)
        {
            return Err(SaveError::Changed);
        }
        Ok(now)
    }
    fn disable(&self, c: &(impl PciConfig + ?Sized)) -> Result<()> {
        if let Some(msi) = self.msi {
            msi.set_flags(c, msi.flags & !MSI_ENABLE)?;
        }
        let value = (self.command & !MASTER_DECODE) | INTX_DISABLE;
        control(c, PCI_COMMAND, value)
    }
    /// Disable MSI, INTx, bus mastering and decoding after the caller
    /// stopped device DMA and masked host interrupts.
    #[inline]
    pub fn quiesce(&self, c: &(impl PciConfig + ?Sized)) -> Result<()> {
        self.matching(c)?.disable(c)
    }
    /// Restore after D0 and link recovery. The caller must have
    /// reinstated all memory and interrupt mappings. Reject a changed
    /// identity or capability layout before writing. Verify BARs and
    /// MSI before restoring the command word. Keep host interrupts
    /// masked until device-specific resume succeeds.
    #[inline]
    pub fn restore(&self, c: &(impl PciConfig + ?Sized)) -> Result<()> {
        let now = self.matching(c)?;
        now.disable(c)?;
        if let Some(p) = self.express {
            p.restore(c)?;
        }
        if now.cache != self.cache {
            c.write16(CACHE, self.cache);
        }
        if now.line != self.line {
            c.write8(LINE, self.line);
        }
        if now.rom != self.rom {
            c.write32(ROM, self.rom);
            check(c, ROM, c.read32(ROM) == self.rom)?;
        }
        for i in (0..6).rev() {
            if self.bars[i] != now.bars[i] {
                c.write32(BAR0 + 4 * i as u16, self.bars[i]);
            }
        }
        for (i, &value) in self.bars.iter().enumerate() {
            let off = BAR0 + 4 * i as u16;
            check(c, off, c.read32(off) == value)?;
        }
        if let Some(msi) = self.msi {
            msi.restore(c)?;
        }
        control(c, PCI_COMMAND, self.command)
    }
}

#[cfg(kani)]
mod proofs;
#[cfg(test)]
mod tests;
