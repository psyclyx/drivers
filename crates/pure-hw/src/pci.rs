//! PCI identity and configuration space, as far as a pure driver needs them.
//!
//! Drivers key their quirk tables on the vendor/device pair the caller read
//! from configuration space (Linux `struct pci_device_id`, `pci_match_id()`).
//! Configuration space itself is impure (ECAM, port `0xCF8`, a hypercall);
//! the caller owns the mechanism and offers it to a driver as a
//! [`PciConfig`] bound to one function, so the driver can walk the
//! capability list ([`Capabilities`], Linux `pci_find_capability()` /
//! `__pci_find_next_cap_ttl()`) and decode vendor-specific capabilities
//! (virtio's `struct virtio_pci_cap`) without knowing how the bytes are
//! fetched.
//!
//! Register offsets and names follow `include/uapi/linux/pci_regs.h`.

/// A PCI vendor/device id pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PciId {
    /// Vendor id (`PCI_VENDOR_ID_*`).
    pub vendor: u16,
    /// Device id.
    pub device: u16,
}

impl PciId {
    /// An id pair.
    #[must_use]
    pub const fn new(vendor: u16, device: u16) -> Self {
        Self { vendor, device }
    }

    /// The vendor/device pair at `PCI_VENDOR_ID`/`PCI_DEVICE_ID` of `cfg`.
    #[inline]
    pub fn read_from<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self::new(cfg.read16(PCI_VENDOR_ID), cfg.read16(PCI_DEVICE_ID))
    }

    /// The subsystem vendor/device pair (`PCI_SUBSYSTEM_VENDOR_ID` /
    /// `PCI_SUBSYSTEM_ID`) of `cfg`.
    #[inline]
    pub fn read_subsystem_from<C: PciConfig + ?Sized>(cfg: &C) -> Self {
        Self::new(
            cfg.read16(PCI_SUBSYSTEM_VENDOR_ID),
            cfg.read16(PCI_SUBSYSTEM_ID),
        )
    }

    /// `PCI_REVISION_ID` of `cfg`.
    #[inline]
    pub fn read_revision_from<C: PciConfig + ?Sized>(cfg: &C) -> u8 {
        cfg.read8(PCI_REVISION_ID)
    }

    /// The 24-bit class code of `cfg` (base class, sub-class, programming
    /// interface: the top three bytes of `PCI_CLASS_REVISION`, as
    /// `pci_dev.class` holds it).
    #[inline]
    pub fn read_class_from<C: PciConfig + ?Sized>(cfg: &C) -> u32 {
        cfg.read32(PCI_CLASS_REVISION) >> 8
    }
}

impl core::fmt::Display for PciId {
    /// `vvvv:dddd`, as `lspci -n` prints it.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "{:04x}:{:04x}", self.vendor, self.device)
    }
}

/// `PCI_VENDOR_ID`: 16 bits.
pub const PCI_VENDOR_ID: u16 = 0x00;
/// `PCI_DEVICE_ID`: 16 bits.
pub const PCI_DEVICE_ID: u16 = 0x02;
/// `PCI_COMMAND`: 16 bits.
pub const PCI_COMMAND: u16 = 0x04;
/// `PCI_STATUS`: 16 bits.
pub const PCI_STATUS: u16 = 0x06;
/// `PCI_STATUS_CAP_LIST`: the function has a capability list.
pub const PCI_STATUS_CAP_LIST: u16 = 0x10;
/// `PCI_REVISION_ID`: 8 bits.
pub const PCI_REVISION_ID: u16 = 0x08;
/// `PCI_CLASS_REVISION`: the class code in the high 24 bits, the revision
/// in the low 8.
pub const PCI_CLASS_REVISION: u16 = 0x08;
/// `PCI_CLASS_DEVICE`: 16 bits, base class and sub-class.
pub const PCI_CLASS_DEVICE: u16 = 0x0a;
/// `PCI_SUBSYSTEM_VENDOR_ID`: 16 bits (type 0 header).
pub const PCI_SUBSYSTEM_VENDOR_ID: u16 = 0x2c;
/// `PCI_SUBSYSTEM_ID`: 16 bits (type 0 header).
pub const PCI_SUBSYSTEM_ID: u16 = 0x2e;
/// `PCI_CAPABILITY_LIST`: 8-bit offset of the first capability.
pub const PCI_CAPABILITY_LIST: u16 = 0x34;
/// `PCI_CAP_LIST_ID`: byte offset of the id within a capability.
pub const PCI_CAP_LIST_ID: u16 = 0;
/// `PCI_CAP_LIST_NEXT`: byte offset of the next pointer within a capability.
pub const PCI_CAP_LIST_NEXT: u16 = 1;
/// `PCI_CAP_FLAGS`: the 16 bits after the header of most capabilities.
pub const PCI_CAP_FLAGS: u16 = 2;
/// `PCI_CAP_ID_MSI`.
pub const PCI_CAP_ID_MSI: u8 = 0x05;
/// `PCI_CAP_ID_VNDR`: vendor specific.
pub const PCI_CAP_ID_VNDR: u8 = 0x09;
/// `PCI_CAP_ID_EXP`: PCI Express.
pub const PCI_CAP_ID_EXP: u8 = 0x10;
/// `PCI_CAP_ID_MSIX`.
pub const PCI_CAP_ID_MSIX: u8 = 0x11;
/// `PCI_STD_NUM_BARS`.
pub const PCI_STD_NUM_BARS: u8 = 6;
/// `PCI_MSIX_FLAGS`: the 16-bit message control word of an MSI-X
/// capability, at this offset into it.
pub const PCI_MSIX_FLAGS: u16 = 2;
/// `PCI_MSIX_FLAGS_QSIZE`: table size minus one, in `PCI_MSIX_FLAGS`.
pub const PCI_MSIX_FLAGS_QSIZE: u16 = 0x7ff;
/// `PCI_MSIX_TABLE`: the 32-bit table offset/BIR word of an MSI-X
/// capability, at this offset into it.
pub const PCI_MSIX_TABLE: u16 = 4;
/// `PCI_MSIX_TABLE_BIR`: the BAR index in `PCI_MSIX_TABLE`.
pub const PCI_MSIX_TABLE_BIR: u32 = 0x7;
/// First byte offset a capability may live at (the standard header ends at
/// 0x40; `__pci_find_next_cap_ttl()` stops below it).
pub const PCI_CAP_MIN_OFFSET: u8 = 0x40;
/// `PCI_FIND_CAP_TTL`: Linux's bound on capability-list length, so a list
/// that loops still terminates.
pub const PCI_FIND_CAP_TTL: u8 = 48;

/// Configuration space of one PCI function, offered by the caller.
///
/// Offsets are byte offsets into the 256-byte (or 4 KiB extended) space.
/// Accesses are naturally aligned to their width. All methods take `&self`
/// like [`Mmio`](crate::mmio::Mmio): the device changes behind the driver's
/// back and exclusive access is a caller-level decision.
///
/// Only the 32-bit accessors are required; the narrow defaults are
/// read-modify-write over dwords, correct on every mechanism. A caller
/// with native narrow access (ECAM) overrides them.
pub trait PciConfig {
    /// Read a naturally aligned 32-bit register.
    fn read32(&self, offset: u16) -> u32;
    /// Write a naturally aligned 32-bit register.
    fn write32(&self, offset: u16, value: u32);

    /// Read a 16-bit register.
    #[inline]
    fn read16(&self, offset: u16) -> u16 {
        let shift = (offset & 2) * 8;
        (self.read32(offset & !3) >> shift) as u16
    }
    /// Read an 8-bit register.
    #[inline]
    fn read8(&self, offset: u16) -> u8 {
        let shift = (offset & 3) * 8;
        (self.read32(offset & !3) >> shift) as u8
    }
    /// Write a 16-bit register.
    #[inline]
    fn write16(&self, offset: u16, value: u16) {
        let shift = (offset & 2) * 8;
        let aligned = offset & !3;
        let old = self.read32(aligned);
        let new = (old & !(0xffff << shift)) | (u32::from(value) << shift);
        self.write32(aligned, new);
    }
    /// Write an 8-bit register.
    #[inline]
    fn write8(&self, offset: u16, value: u8) {
        let shift = (offset & 3) * 8;
        let aligned = offset & !3;
        let old = self.read32(aligned);
        let new = (old & !(0xff << shift)) | (u32::from(value) << shift);
        self.write32(aligned, new);
    }

    /// Does the function report a capability list (`PCI_STATUS_CAP_LIST`)?
    #[inline]
    fn has_capabilities(&self) -> bool {
        self.read16(PCI_STATUS) & PCI_STATUS_CAP_LIST != 0
    }
    /// Walk the capability list.
    #[inline]
    fn capabilities(&self) -> Capabilities<'_, Self> {
        Capabilities::new(self)
    }
    /// Offset of the first capability with `id` (Linux
    /// `pci_find_capability()`), or `None`.
    #[inline]
    fn find_capability(&self, id: u8) -> Option<Capability> {
        self.capabilities().find(|c| c.id == id)
    }
}

impl<C: PciConfig + ?Sized> PciConfig for &C {
    #[inline]
    fn read32(&self, offset: u16) -> u32 {
        (**self).read32(offset)
    }
    #[inline]
    fn write32(&self, offset: u16, value: u32) {
        (**self).write32(offset, value);
    }
    #[inline]
    fn read16(&self, offset: u16) -> u16 {
        (**self).read16(offset)
    }
    #[inline]
    fn read8(&self, offset: u16) -> u8 {
        (**self).read8(offset)
    }
    #[inline]
    fn write16(&self, offset: u16, value: u16) {
        (**self).write16(offset, value);
    }
    #[inline]
    fn write8(&self, offset: u16, value: u8) {
        (**self).write8(offset, value);
    }
}

/// One entry of a function's capability list.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Capability {
    /// Byte offset of the capability header in configuration space.
    pub offset: u8,
    /// `PCI_CAP_LIST_ID` (`PCI_CAP_ID_*`).
    pub id: u8,
    /// `PCI_CAP_LIST_NEXT`, with the low two bits already masked.
    pub next: u8,
}

impl Capability {
    /// Byte offset `rel` into this capability.
    #[inline]
    #[must_use]
    pub const fn at(&self, rel: u16) -> u16 {
        self.offset as u16 + rel
    }
    /// The byte at `rel` into this capability. Vendor-specific
    /// capabilities keep their length at `rel == 2` (`cap_len`).
    #[inline]
    pub fn read8<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u8 {
        cfg.read8(self.at(rel))
    }
    /// The 16-bit word at `rel` into this capability.
    #[inline]
    pub fn read16<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u16 {
        cfg.read16(self.at(rel))
    }
    /// The 32-bit dword at `rel` into this capability.
    #[inline]
    pub fn read32<C: PciConfig + ?Sized>(&self, cfg: &C, rel: u16) -> u32 {
        cfg.read32(self.at(rel))
    }
    /// For a vendor-specific capability (`PCI_CAP_ID_VNDR`): the `cap_len`
    /// byte at offset 2, the whole structure's length.
    #[inline]
    pub fn vendor_len<C: PciConfig + ?Sized>(&self, cfg: &C) -> u8 {
        self.read8(cfg, 2)
    }
}

/// Iterator over a function's capability list (Linux
/// `__pci_find_next_cap_ttl()`): follows `next` pointers from
/// `PCI_CAPABILITY_LIST`, stops at a pointer below
/// [`PCI_CAP_MIN_OFFSET`], at an id of `0xff` (a read of nothing), or
/// after [`PCI_FIND_CAP_TTL`] entries so a corrupt, looping list ends.
///
/// Yields nothing when `PCI_STATUS` does not advertise a list.
#[derive(Debug)]
pub struct Capabilities<'a, C: ?Sized> {
    cfg: &'a C,
    pos: u8,
    ttl: u8,
}

impl<'a, C: PciConfig + ?Sized> Capabilities<'a, C> {
    /// Start walking `cfg`'s capability list.
    pub fn new(cfg: &'a C) -> Self {
        let pos = if cfg.has_capabilities() {
            cfg.read8(PCI_CAPABILITY_LIST) & !3
        } else {
            0
        };
        Self {
            cfg,
            pos,
            ttl: PCI_FIND_CAP_TTL,
        }
    }
}

impl<C: PciConfig + ?Sized> Iterator for Capabilities<'_, C> {
    type Item = Capability;

    fn next(&mut self) -> Option<Capability> {
        if self.pos < PCI_CAP_MIN_OFFSET || self.ttl == 0 {
            return None;
        }
        self.ttl -= 1;
        let offset = self.pos;
        let id = self.cfg.read8(u16::from(offset) + PCI_CAP_LIST_ID);
        if id == 0xff {
            self.pos = 0;
            return None;
        }
        let next = self.cfg.read8(u16::from(offset) + PCI_CAP_LIST_NEXT) & !3;
        self.pos = next;
        Some(Capability { offset, id, next })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::cell::RefCell;

    /// A 256-byte configuration space behind `RefCell` (the trait takes
    /// `&self`).
    struct Bytes(RefCell<[u8; 256]>);

    impl Bytes {
        fn new() -> Self {
            let mut b = [0u8; 256];
            b[0..2].copy_from_slice(&0x1af4u16.to_le_bytes());
            b[2..4].copy_from_slice(&0x1041u16.to_le_bytes());
            b[0x2c..0x2e].copy_from_slice(&0x1af4u16.to_le_bytes());
            b[0x2e..0x30].copy_from_slice(&0x0001u16.to_le_bytes());
            Self(RefCell::new(b))
        }
        fn with_caps(self, caps: &[(u8, u8, u8)]) -> Self {
            {
                let mut b = self.0.borrow_mut();
                b[PCI_STATUS as usize] |= PCI_STATUS_CAP_LIST as u8;
                b[PCI_CAPABILITY_LIST as usize] = caps.first().map_or(0, |c| c.0);
                for (i, (off, id, len)) in caps.iter().enumerate() {
                    let off = *off as usize;
                    b[off] = *id;
                    b[off + 1] = caps.get(i + 1).map_or(0, |c| c.0);
                    b[off + 2] = *len;
                }
            }
            self
        }
    }

    impl PciConfig for Bytes {
        fn read32(&self, offset: u16) -> u32 {
            let b = self.0.borrow();
            let o = offset as usize & !3;
            u32::from_le_bytes([b[o], b[o + 1], b[o + 2], b[o + 3]])
        }
        fn write32(&self, offset: u16, value: u32) {
            let mut b = self.0.borrow_mut();
            let o = offset as usize & !3;
            b[o..o + 4].copy_from_slice(&value.to_le_bytes());
        }
    }

    #[test]
    fn display_is_lspci_style() {
        assert_eq!(std::format!("{}", PciId::new(0x8086, 0x0953)), "8086:0953");
        assert_eq!(
            PciId::new(1, 2),
            PciId {
                vendor: 1,
                device: 2
            }
        );
    }

    #[test]
    fn ids_and_narrow_defaults() {
        let c = Bytes::new();
        assert_eq!(PciId::read_from(&c), PciId::new(0x1af4, 0x1041));
        assert_eq!(PciId::read_subsystem_from(&c), PciId::new(0x1af4, 1));
        c.write8(0x09, 0xab);
        c.write16(0x0a, 0xcdef);
        assert_eq!(c.read32(0x08), 0xcdef_ab00);
        assert_eq!(PciId::read_revision_from(&c), 0);
        assert_eq!(PciId::read_class_from(&c), 0x00cd_efab);
        c.write8(0x08, 0x21);
        assert_eq!(PciId::read_revision_from(&c), 0x21);
        assert_eq!(c.read16(PCI_CLASS_DEVICE), 0xcdef);
        assert_eq!(c.read8(0x09), 0xab);
        assert_eq!(c.read16(0x0a), 0xcdef);
        let r: &Bytes = &c;
        assert_eq!(r.read16(0x0a), 0xcdef);
        assert!(!c.has_capabilities());
        assert_eq!(c.capabilities().count(), 0);
    }

    #[test]
    fn walks_the_list_in_order() {
        let c = Bytes::new().with_caps(&[
            (0x40, PCI_CAP_ID_MSIX, 12),
            (0x50, PCI_CAP_ID_VNDR, 16),
            (0x70, PCI_CAP_ID_VNDR, 20),
            (0x90, PCI_CAP_ID_EXP, 0x3c),
        ]);
        let caps: std::vec::Vec<Capability> = c.capabilities().collect();
        assert_eq!(caps.len(), 4);
        assert_eq!(
            caps[0],
            Capability {
                offset: 0x40,
                id: PCI_CAP_ID_MSIX,
                next: 0x50
            }
        );
        assert_eq!(caps[3].next, 0);
        assert_eq!(c.find_capability(PCI_CAP_ID_EXP).unwrap().offset, 0x90);
        assert_eq!(c.find_capability(PCI_CAP_ID_MSI), None);
        let vendor: std::vec::Vec<u8> = c
            .capabilities()
            .filter(|cap| cap.id == PCI_CAP_ID_VNDR)
            .map(|cap| cap.vendor_len(&c))
            .collect();
        assert_eq!(vendor, [16, 20]);
        assert_eq!(caps[1].at(8), 0x58);
        assert_eq!(caps[1].read8(&c, 2), 16);
        assert_eq!(
            caps[1].read16(&c, 0),
            u16::from_le_bytes([PCI_CAP_ID_VNDR, 0x70])
        );
        assert_eq!(caps[1].read32(&c, 0) & 0xff, u32::from(PCI_CAP_ID_VNDR));
    }

    #[test]
    fn corrupt_lists_terminate() {
        // A loop: 0x40 -> 0x50 -> 0x40 ...
        let c = Bytes::new().with_caps(&[(0x40, 1, 0), (0x50, 2, 0)]);
        c.write8(0x51, 0x40);
        assert_eq!(c.capabilities().count(), usize::from(PCI_FIND_CAP_TTL));
        // A pointer into the standard header stops the walk.
        c.write8(0x51, 0x3c);
        assert_eq!(c.capabilities().count(), 2);
        // An id of 0xff is "nothing there".
        c.write8(0x51, 0x60);
        c.write8(0x60, 0xff);
        assert_eq!(c.capabilities().count(), 2);
        // The first pointer's low bits are masked (spec: reserved, zero).
        c.write8(PCI_CAPABILITY_LIST, 0x43);
        assert_eq!(c.capabilities().next().unwrap().offset, 0x40);
    }
}
