//! Capability lists beyond `pure_hw::pci::Capabilities`: the extended
//! capability walk at `0x100+` (`PCI_FIND_NEXT_EXT_CAP`,
//! `pci_find_ext_capability()`), the configuration-space size test
//! (`pci_cfg_space_size()`), and [`PcieCap`], the PCI Express capability
//! handle whose accessors apply `pcie_capability_read_word()`'s rules for
//! registers a v1 capability or a port type does not implement.

use pure_hw::PciConfig;
use pure_hw::pci::{Capability, PCI_CAP_ID_EXP};

use crate::regs::{
    PCI_CAP_ID_PCIX, PCI_CFG_SPACE_EXP_SIZE, PCI_CFG_SPACE_SIZE, PCI_CLASS_BRIDGE_HOST,
    PCI_ERROR_RESPONSE, PCI_EXP_FLAGS, PCI_VENDOR_ID, PCI_X_STATUS, PCI_X_STATUS_266MHZ,
    PCI_X_STATUS_533MHZ, ext_cap_id, ext_cap_next, ext_cap_ver,
};
use crate::wire::pcie::{ExpInfo, PortType, unimplemented_read};

/// Linux's TTL for the extended list: `(4096 - 256) / 8`, so a corrupt,
/// looping list ends.
pub const PCI_FIND_EXT_CAP_TTL: u16 = (PCI_CFG_SPACE_EXP_SIZE - PCI_CFG_SPACE_SIZE) / 8;

/// One entry of the extended capability list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtCapability {
    /// Byte offset of the header (`>= 0x100`, dword aligned).
    pub offset: u16,
    /// `PCI_EXT_CAP_ID`.
    pub id: u16,
    /// `PCI_EXT_CAP_VER`.
    pub version: u8,
    /// `PCI_EXT_CAP_NEXT` (0 at the end).
    pub next: u16,
}

impl ExtCapability {
    /// Byte offset `rel` into this capability.
    #[inline]
    #[must_use]
    pub const fn at(&self, rel: u16) -> u16 {
        self.offset + rel
    }
    /// The dword at `rel` into this capability.
    #[inline]
    pub fn read32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u32 {
        cfg.read32(self.at(rel))
    }
    /// The word at `rel`.
    #[inline]
    pub fn read16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u16 {
        cfg.read16(self.at(rel))
    }
    /// Write the dword at `rel`.
    #[inline]
    pub fn write32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, v: u32) {
        cfg.write32(self.at(rel), v);
    }
    /// Write the word at `rel`.
    #[inline]
    pub fn write16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, v: u16) {
        cfg.write16(self.at(rel), v);
    }
    /// `pci_clear_and_set_config_dword()` on the dword at `rel`.
    #[inline]
    pub fn clear_and_set32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, clear: u32, set: u32) {
        let v = (self.read32(cfg, rel) & !clear) | set;
        self.write32(cfg, rel, v);
    }
    /// `pci_clear_and_set_config_word()` on the word at `rel`.
    #[inline]
    pub fn clear_and_set16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16, clear: u16, set: u16) {
        let v = (self.read16(cfg, rel) & !clear) | set;
        self.write16(cfg, rel, v);
    }
}

/// Iterator over the extended capability list (`PCI_FIND_NEXT_EXT_CAP`):
/// starts at `0x100`, stops at a zero header (no list), an all-ones
/// header (no extended space), a next pointer below `0x100`, or after
/// [`PCI_FIND_EXT_CAP_TTL`] entries.
#[derive(Debug)]
pub struct ExtCapabilities<'a, C: ?Sized> {
    cfg: &'a C,
    pos: u16,
    ttl: u16,
}

impl<'a, C: PciConfig + ?Sized> ExtCapabilities<'a, C> {
    /// Start the walk.
    pub const fn new(cfg: &'a C) -> Self {
        Self {
            cfg,
            pos: PCI_CFG_SPACE_SIZE,
            ttl: PCI_FIND_EXT_CAP_TTL,
        }
    }
}

impl<C: PciConfig + ?Sized> Iterator for ExtCapabilities<'_, C> {
    type Item = ExtCapability;

    fn next(&mut self) -> Option<ExtCapability> {
        if self.pos < PCI_CFG_SPACE_SIZE || self.ttl == 0 {
            return None;
        }
        self.ttl -= 1;
        let header = self.cfg.read32(self.pos);
        if header == 0 || header == PCI_ERROR_RESPONSE {
            self.pos = 0;
            return None;
        }
        let cap = ExtCapability {
            offset: self.pos,
            id: ext_cap_id(header),
            version: ext_cap_ver(header),
            next: ext_cap_next(header),
        };
        self.pos = cap.next;
        Some(cap)
    }
}

/// Walk the extended capability list of `cfg`.
pub fn ext_capabilities<C: PciConfig + ?Sized>(cfg: &C) -> ExtCapabilities<'_, C> {
    ExtCapabilities::new(cfg)
}

/// `pci_find_ext_capability()`: the first extended capability with `id`.
pub fn find_ext_capability<C: PciConfig + ?Sized>(cfg: &C, id: u16) -> Option<ExtCapability> {
    ext_capabilities(cfg).find(|c| c.id == id)
}

/// `pci_ext_cfg_is_aliased()`: does every 256-byte block of the extended
/// space read back the vendor/device dword (the standard header aliased
/// 16 times, as some old chipsets do)?
pub fn ext_cfg_is_aliased<C: PciConfig + ?Sized>(cfg: &C) -> bool {
    let header = cfg.read32(PCI_VENDOR_ID);
    let mut pos = PCI_CFG_SPACE_SIZE;
    while pos < PCI_CFG_SPACE_EXP_SIZE {
        if cfg.read32(pos) != header {
            return false;
        }
        pos += PCI_CFG_SPACE_SIZE;
    }
    true
}

/// `pci_cfg_space_size_ext()`: 4 KiB if the first extended dword reads
/// as something other than all ones and the space is not aliased.
pub fn cfg_space_size_ext<C: PciConfig + ?Sized>(cfg: &C) -> u16 {
    let status = cfg.read32(PCI_CFG_SPACE_SIZE);
    if status == PCI_ERROR_RESPONSE || ext_cfg_is_aliased(cfg) {
        PCI_CFG_SPACE_SIZE
    } else {
        PCI_CFG_SPACE_EXP_SIZE
    }
}

/// `pci_cfg_space_size()`: host bridges, PCI Express functions and
/// PCI-X 266/533 functions may have 4 KiB; everything else has 256 bytes.
/// `class` is the 16-bit base/sub class.
pub fn cfg_space_size<C: PciConfig + ?Sized>(cfg: &C, class: u16, is_pcie: bool) -> u16 {
    if class == PCI_CLASS_BRIDGE_HOST || is_pcie {
        return cfg_space_size_ext(cfg);
    }
    match cfg.find_capability(PCI_CAP_ID_PCIX) {
        Some(c) => {
            let status = c.read32(cfg, PCI_X_STATUS);
            if status & (PCI_X_STATUS_266MHZ | PCI_X_STATUS_533MHZ) != 0 {
                cfg_space_size_ext(cfg)
            } else {
                PCI_CFG_SPACE_SIZE
            }
        }
        None => PCI_CFG_SPACE_SIZE,
    }
}

/// The PCI Express capability of a function (`dev->pcie_cap` and
/// `dev->pcie_flags_reg`), with accessors that return zero for registers
/// this capability does not implement and refuse to write them
/// (`pcie_capability_read_word()`, `pcie_capability_write_word()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PcieCap {
    /// Capability offset in configuration space.
    pub pos: u8,
    /// `PCI_EXP_FLAGS` decoded.
    pub info: ExpInfo,
}

impl PcieCap {
    /// From a capability-list entry with `id == PCI_CAP_ID_EXP`.
    pub fn read_from<C: PciConfig + ?Sized>(cfg: &C, cap: Capability) -> Self {
        Self {
            pos: cap.offset,
            info: ExpInfo::decode(cap.read16(cfg, PCI_EXP_FLAGS)),
        }
    }
    /// `pci_find_capability(dev, PCI_CAP_ID_EXP)`.
    pub fn find<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        cfg.find_capability(PCI_CAP_ID_EXP)
            .map(|c| Self::read_from(cfg, c))
    }
    /// A capability whose type `set_pcie_port_type()` corrected.
    #[must_use]
    pub const fn with_type(mut self, ty: PortType) -> Self {
        self.info.port_type = ty;
        self
    }
    /// `pci_pcie_type()`.
    #[must_use]
    pub const fn port_type(&self) -> PortType {
        self.info.port_type
    }
    /// `pcie_cap_version()`.
    #[must_use]
    pub const fn version(&self) -> u8 {
        self.info.version
    }
    /// `pcie_capability_reg_implemented()`.
    #[must_use]
    pub const fn implements(&self, reg: u16) -> bool {
        self.info.implements(reg)
    }
    /// Byte offset of `reg` in configuration space.
    #[inline]
    #[must_use]
    pub const fn at(&self, reg: u16) -> u16 {
        self.pos as u16 + reg
    }
    /// `pcie_capability_read_word()`: zero for an unimplemented register
    /// (with the downstream-port `SLTSTA.PDS` exception), and zero where
    /// the device answered all ones (Linux resets a failed read to 0).
    pub fn read16<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16) -> u16 {
        if !self.implements(reg) {
            return unimplemented_read(reg, self.info.port_type) as u16;
        }
        cfg.read16(self.at(reg))
    }
    /// `pcie_capability_read_dword()`.
    pub fn read32<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16) -> u32 {
        if !self.implements(reg) {
            return unimplemented_read(reg, self.info.port_type);
        }
        cfg.read32(self.at(reg))
    }
    /// `pcie_capability_write_word()`: `false` (nothing written) for an
    /// unimplemented register.
    pub fn write16<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16, v: u16) -> bool {
        if !self.implements(reg) {
            return false;
        }
        cfg.write16(self.at(reg), v);
        true
    }
    /// `pcie_capability_write_dword()`.
    pub fn write32<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16, v: u32) -> bool {
        if !self.implements(reg) {
            return false;
        }
        cfg.write32(self.at(reg), v);
        true
    }
    /// `pcie_capability_clear_and_set_word()`.
    pub fn clear_and_set16<C: PciConfig + ?Sized>(
        &self,
        cfg: &C,
        reg: u16,
        clear: u16,
        set: u16,
    ) -> bool {
        if !self.implements(reg) {
            return false;
        }
        let v = (self.read16(cfg, reg) & !clear) | set;
        self.write16(cfg, reg, v)
    }
    /// `pcie_capability_set_word()`.
    pub fn set16<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16, set: u16) -> bool {
        self.clear_and_set16(cfg, reg, 0, set)
    }
    /// `pcie_capability_clear_word()`.
    pub fn clear16<C: PciConfig + ?Sized>(&self, cfg: &C, reg: u16, clear: u16) -> bool {
        self.clear_and_set16(cfg, reg, clear, 0)
    }
    /// `pcie_capability_clear_and_set_dword()`.
    pub fn clear_and_set32<C: PciConfig + ?Sized>(
        &self,
        cfg: &C,
        reg: u16,
        clear: u32,
        set: u32,
    ) -> bool {
        if !self.implements(reg) {
            return false;
        }
        let v = (self.read32(cfg, reg) & !clear) | set;
        self.write32(cfg, reg, v)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::regs::{
        PCI_EXP_DEVCAP2, PCI_EXP_LNKSTA, PCI_EXP_SLTSTA, PCI_EXP_SLTSTA_PDS, PCI_EXT_CAP_ID_ACS,
        PCI_EXT_CAP_ID_ERR, PCI_EXT_CAP_ID_L1SS, ext_cap_header,
    };
    use pure_hw::ArrayMmio;
    use pure_hw::pci::{PCI_CAPABILITY_LIST, PCI_STATUS, PCI_STATUS_CAP_LIST};

    fn space() -> ArrayMmio<1024> {
        let c = ArrayMmio::<1024>::new();
        c.write32(0, 0x1234_8086);
        c
    }

    #[test]
    fn ext_walk_and_find() {
        let c = space();
        c.write32(0x100, ext_cap_header(PCI_EXT_CAP_ID_ERR, 2, 0x148));
        c.write32(0x148, ext_cap_header(PCI_EXT_CAP_ID_ACS, 1, 0x160));
        c.write32(0x160, ext_cap_header(PCI_EXT_CAP_ID_L1SS, 1, 0));
        let v: std::vec::Vec<_> = ext_capabilities(&c).collect();
        assert_eq!(v.len(), 3);
        assert_eq!(v[0].id, PCI_EXT_CAP_ID_ERR);
        assert_eq!(v[0].version, 2);
        assert_eq!(v[1].offset, 0x148);
        assert_eq!(v[2].next, 0);
        let l1 = find_ext_capability(&c, PCI_EXT_CAP_ID_L1SS).unwrap();
        assert_eq!(l1.at(8), 0x168);
        l1.write32(&c, 8, 0xf);
        l1.clear_and_set32(&c, 8, 0x5, 0x10);
        assert_eq!(l1.read32(&c, 8), 0x1a);
        l1.write16(&c, 4, 0xbeef);
        l1.clear_and_set16(&c, 4, 0xf, 0);
        assert_eq!(l1.read16(&c, 4), 0xbee0);
        assert_eq!(find_ext_capability(&c, 0x7f), None);
        // A loop terminates.
        c.write32(0x160, ext_cap_header(PCI_EXT_CAP_ID_L1SS, 1, 0x100));
        assert_eq!(
            ext_capabilities(&c).count(),
            usize::from(PCI_FIND_EXT_CAP_TTL)
        );
        // A pointer below 0x100 stops the walk.
        c.write32(0x160, ext_cap_header(PCI_EXT_CAP_ID_L1SS, 1, 0x40));
        assert_eq!(ext_capabilities(&c).count(), 3);
        // No extended space: zero header.
        let e = ArrayMmio::<1024>::new();
        assert_eq!(ext_capabilities(&e).count(), 0);
        // 256-byte space: all ones.
        let s = ArrayMmio::<64>::new();
        assert_eq!(ext_capabilities(&s).count(), 0);
    }

    #[test]
    fn space_sizes() {
        let c = space();
        // PCIe: extended dword readable, not aliased.
        c.write32(0x100, ext_cap_header(PCI_EXT_CAP_ID_ERR, 2, 0));
        assert_eq!(cfg_space_size(&c, 0x0200, true), 4096);
        // Aliased: every block mirrors the header.
        let a = space();
        for p in (0x100..0x1000).step_by(0x100) {
            a.write32(p, 0x1234_8086);
        }
        assert!(ext_cfg_is_aliased(&a));
        assert_eq!(cfg_space_size(&a, 0x0600, false), 256);
        // Conventional, no PCI-X: 256.
        assert_eq!(cfg_space_size(&c, 0x0200, false), 256);
        // PCI-X 266 capable: extended.
        c.write16(PCI_STATUS, PCI_STATUS_CAP_LIST);
        c.write8(PCI_CAPABILITY_LIST, 0x40);
        c.write8(0x40, PCI_CAP_ID_PCIX);
        c.write32(0x44, PCI_X_STATUS_266MHZ);
        assert_eq!(cfg_space_size(&c, 0x0200, false), 4096);
        c.write32(0x44, 0);
        assert_eq!(cfg_space_size(&c, 0x0200, false), 256);
        // Only 256 bytes: all ones at 0x100.
        let s = ArrayMmio::<64>::new();
        assert_eq!(cfg_space_size(&s, 0x0200, true), 256);
    }

    #[test]
    fn pcie_cap_rules() {
        let c = space();
        c.write16(PCI_STATUS, PCI_STATUS_CAP_LIST);
        c.write8(PCI_CAPABILITY_LIST, 0x70);
        // v1 endpoint.
        c.write32(0x70, (0x0001u32 << 16) | u32::from(PCI_CAP_ID_EXP));
        c.write16(0x70 + PCI_EXP_LNKSTA, 0x1011);
        let p = PcieCap::find(&c).unwrap();
        assert_eq!(p.pos, 0x70);
        assert_eq!(p.version(), 1);
        assert_eq!(p.port_type(), PortType::Endpoint);
        assert_eq!(p.read16(&c, PCI_EXP_LNKSTA), 0x1011);
        assert_eq!(p.read16(&c, PCI_EXP_DEVCAP2), 0);
        assert_eq!(p.read16(&c, PCI_EXP_SLTSTA), 0);
        assert!(!p.write16(&c, PCI_EXP_DEVCAP2, 1));
        assert!(!p.clear_and_set32(&c, PCI_EXP_DEVCAP2, 0, 1));
        assert_eq!(c.read32(0x70 + PCI_EXP_DEVCAP2), 0);
        // A downstream port without slot registers reads PDS.
        let d = p.with_type(PortType::Downstream);
        assert_eq!(d.read16(&c, PCI_EXP_SLTSTA), PCI_EXP_SLTSTA_PDS);
        assert_eq!(d.read32(&c, PCI_EXP_SLTSTA), u32::from(PCI_EXP_SLTSTA_PDS));
        assert!(p.set16(&c, PCI_EXP_LNKSTA, 0x2000));
        assert_eq!(p.read16(&c, PCI_EXP_LNKSTA), 0x3011);
        assert!(p.clear16(&c, PCI_EXP_LNKSTA, 0x0011));
        assert_eq!(p.read16(&c, PCI_EXP_LNKSTA), 0x3000);
        assert!(p.write32(&c, PCI_EXP_LNKSTA - 2, 0x5555_6666));
        assert_eq!(p.read32(&c, PCI_EXP_LNKSTA - 2), 0x5555_6666);
        assert_eq!(p.at(4), 0x74);
    }
}
