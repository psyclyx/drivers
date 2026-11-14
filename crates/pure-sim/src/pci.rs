//! A PCI function's configuration space as plain bytes.
//!
//! Drivers read configuration space through [`pure_hw::PciConfig`]: the id
//! a quirk table is keyed on, the capability list a virtio transport is
//! located through, the odd register Linux pokes at probe (`TCSEL`,
//! `PCICFG_DESC_RING_STATUS`). A model or a test needs the same 256 bytes
//! behind the same trait; [`ConfigBytes`] is that, with builders for the
//! header fields and a capability list so a test can say what the function
//! looks like in a few lines.
//!
//! Reads beyond the 256 bytes return all ones (what a bus returns for
//! nothing there); writes beyond are dropped.

use std::cell::RefCell;

use pure_hw::pci::{
    PCI_CAPABILITY_LIST, PCI_CLASS_REVISION, PCI_DEVICE_ID, PCI_REVISION_ID, PCI_STATUS,
    PCI_STATUS_CAP_LIST, PCI_SUBSYSTEM_ID, PCI_SUBSYSTEM_VENDOR_ID, PCI_VENDOR_ID, PciConfig,
    PciId,
};

/// Bytes in a conventional configuration space.
pub const LEN: usize = 256;

/// 256 bytes of configuration space behind `RefCell` ([`PciConfig`] takes
/// `&self`, as the device changes behind the driver's back).
#[derive(Debug, Clone)]
pub struct ConfigBytes {
    bytes: RefCell<[u8; LEN]>,
    /// Where the next [`add_capability`](Self::add_capability) lands.
    next_cap: u8,
}

impl Default for ConfigBytes {
    fn default() -> Self {
        Self::new()
    }
}

impl ConfigBytes {
    /// All zeros: no function at all (`PCI_VENDOR_ID` reads 0).
    #[must_use]
    pub fn new() -> Self {
        Self {
            bytes: RefCell::new([0; LEN]),
            next_cap: 0x40,
        }
    }
    /// From an image.
    #[must_use]
    pub fn from_bytes(bytes: [u8; LEN]) -> Self {
        Self {
            bytes: RefCell::new(bytes),
            next_cap: 0x40,
        }
    }
    /// Set `PCI_VENDOR_ID`/`PCI_DEVICE_ID`.
    #[must_use]
    pub fn with_id(self, id: PciId) -> Self {
        self.set16(PCI_VENDOR_ID, id.vendor);
        self.set16(PCI_DEVICE_ID, id.device);
        self
    }
    /// Set `PCI_SUBSYSTEM_VENDOR_ID`/`PCI_SUBSYSTEM_ID`.
    #[must_use]
    pub fn with_subsystem(self, id: PciId) -> Self {
        self.set16(PCI_SUBSYSTEM_VENDOR_ID, id.vendor);
        self.set16(PCI_SUBSYSTEM_ID, id.device);
        self
    }
    /// Set `PCI_REVISION_ID`.
    #[must_use]
    pub fn with_revision(self, revision: u8) -> Self {
        self.set8(PCI_REVISION_ID, revision);
        self
    }
    /// Set the 24-bit class code (base class, sub-class, programming
    /// interface) without touching the revision.
    #[must_use]
    pub fn with_class(self, class: u32) -> Self {
        let rev = u32::from(self.get8(PCI_REVISION_ID));
        self.set32(PCI_CLASS_REVISION, (class << 8) | rev);
        self
    }
    /// Append a capability of `len` bytes with `id` and `body` (the bytes
    /// after the two-byte header; `body` may be shorter than `len - 2`,
    /// the rest stays zero) to the list, setting `PCI_STATUS_CAP_LIST`.
    /// Capabilities are placed from `0x40` upwards, dword aligned.
    /// Returns the offset of the new capability.
    pub fn add_capability(&mut self, id: u8, len: u8, body: &[u8]) -> u8 {
        let pos = self.next_cap;
        let p = usize::from(pos);
        assert!(p + usize::from(len) <= LEN, "capability list overflows");
        {
            let mut b = self.bytes.borrow_mut();
            b[p] = id;
            b[p + 1] = 0;
            for (i, v) in body
                .iter()
                .enumerate()
                .take(usize::from(len).saturating_sub(2))
            {
                b[p + 2 + i] = *v;
            }
            if b[PCI_STATUS as usize] & PCI_STATUS_CAP_LIST as u8 == 0 {
                b[PCI_STATUS as usize] |= PCI_STATUS_CAP_LIST as u8;
                b[PCI_CAPABILITY_LIST as usize] = pos;
            } else {
                // Link from the previous capability.
                let mut cur = usize::from(b[PCI_CAPABILITY_LIST as usize] & !3);
                while b[cur + 1] & !3 != 0 {
                    cur = usize::from(b[cur + 1] & !3);
                }
                b[cur + 1] = pos;
            }
        }
        self.next_cap = ((p + usize::from(len) + 3) & !3) as u8;
        pos
    }
    /// The raw bytes.
    #[must_use]
    pub fn bytes(&self) -> [u8; LEN] {
        *self.bytes.borrow()
    }
    /// Byte at `offset` (0xff beyond the end).
    #[must_use]
    pub fn get8(&self, offset: u16) -> u8 {
        self.bytes
            .borrow()
            .get(usize::from(offset))
            .copied()
            .unwrap_or(0xff)
    }
    /// Little-endian word at `offset`.
    #[must_use]
    pub fn get16(&self, offset: u16) -> u16 {
        u16::from_le_bytes([self.get8(offset), self.get8(offset + 1)])
    }
    /// Little-endian dword at `offset`.
    #[must_use]
    pub fn get32(&self, offset: u16) -> u32 {
        u32::from_le_bytes([
            self.get8(offset),
            self.get8(offset + 1),
            self.get8(offset + 2),
            self.get8(offset + 3),
        ])
    }
    /// Store a byte (dropped beyond the end).
    pub fn set8(&self, offset: u16, v: u8) {
        if let Some(b) = self.bytes.borrow_mut().get_mut(usize::from(offset)) {
            *b = v;
        }
    }
    /// Store a little-endian word.
    pub fn set16(&self, offset: u16, v: u16) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            self.set8(offset + i as u16, b);
        }
    }
    /// Store a little-endian dword.
    pub fn set32(&self, offset: u16, v: u32) {
        for (i, b) in v.to_le_bytes().into_iter().enumerate() {
            self.set8(offset + i as u16, b);
        }
    }
}

impl PciConfig for ConfigBytes {
    fn read32(&self, offset: u16) -> u32 {
        self.get32(offset & !3)
    }
    fn write32(&self, offset: u16, value: u32) {
        self.set32(offset & !3, value);
    }
    fn read16(&self, offset: u16) -> u16 {
        self.get16(offset & !1)
    }
    fn read8(&self, offset: u16) -> u8 {
        self.get8(offset)
    }
    fn write16(&self, offset: u16, value: u16) {
        self.set16(offset & !1, value);
    }
    fn write8(&self, offset: u16, value: u8) {
        self.set8(offset, value);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::pci::{PCI_CAP_ID_MSIX, PCI_CAP_ID_VNDR};

    #[test]
    fn header_builders_and_widths() {
        let c = ConfigBytes::new()
            .with_id(PciId::new(0x8086, 0x2668))
            .with_subsystem(PciId::new(0x1af4, 0x1100))
            .with_revision(1)
            .with_class(0x04_0300);
        assert_eq!(PciId::read_from(&c), PciId::new(0x8086, 0x2668));
        assert_eq!(PciId::read_subsystem_from(&c), PciId::new(0x1af4, 0x1100));
        assert_eq!(PciId::read_revision_from(&c), 1);
        assert_eq!(PciId::read_class_from(&c), 0x04_0300);
        assert_eq!(c.read32(0x08), 0x0403_0001);
        c.write8(0x44, 0x07);
        c.write16(0x46, 0xbeef);
        assert_eq!(c.read32(0x44), 0xbeef_0007);
        assert_eq!(c.read8(0x45), 0);
        assert_eq!(c.read16(0x44), 7);
        // Beyond the end: all ones on read, dropped on write.
        assert_eq!(c.read32(0x100), u32::MAX);
        c.write32(0x100, 1);
        assert_eq!(c.read32(0x100), u32::MAX);
        assert!(!c.has_capabilities());
    }

    #[test]
    fn capability_list_links_in_order() {
        let mut c = ConfigBytes::new().with_id(PciId::new(0x1af4, 0x1041));
        let a = c.add_capability(PCI_CAP_ID_MSIX, 12, &[0x03, 0x00, 0x04]);
        let b = c.add_capability(PCI_CAP_ID_VNDR, 16, &[16, 1, 4]);
        let d = c.add_capability(PCI_CAP_ID_VNDR, 20, &[20, 2, 4]);
        assert_eq!((a, b, d), (0x40, 0x4c, 0x5c));
        assert!(c.has_capabilities());
        let caps: Vec<_> = c.capabilities().collect();
        assert_eq!(caps.len(), 3);
        assert_eq!(caps[0].id, PCI_CAP_ID_MSIX);
        assert_eq!(caps[0].next, 0x4c);
        assert_eq!(caps[1].vendor_len(&c), 16);
        assert_eq!(caps[2].vendor_len(&c), 20);
        assert_eq!(caps[2].next, 0);
        assert_eq!(c.find_capability(PCI_CAP_ID_VNDR).unwrap().offset, 0x4c);
        let img = c.bytes();
        assert_eq!(ConfigBytes::from_bytes(img).bytes(), img);
    }
}
