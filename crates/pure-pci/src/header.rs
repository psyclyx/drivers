//! The common configuration header decoded (`pci_setup_device()`'s
//! reads): identity, class, header type, the interrupt pin, the subsystem
//! ids of a type 0 header and the bus numbers of a type 1 header; plus
//! the presence tests `pci_bus_generic_read_dev_vendor_id()` applies to
//! the vendor/device dword.

use pure_hw::{PciConfig, PciId};

use crate::regs::{
    PCI_CLASS_REVISION, PCI_COMMAND, PCI_ERROR_RESPONSE, PCI_HEADER_TYPE, PCI_HEADER_TYPE_BRIDGE,
    PCI_HEADER_TYPE_CARDBUS, PCI_HEADER_TYPE_MASK, PCI_HEADER_TYPE_MFD, PCI_HEADER_TYPE_NORMAL,
    PCI_INTERRUPT_LINE, PCI_INTERRUPT_PIN, PCI_PRIMARY_BUS, PCI_STATUS, PCI_SUBSYSTEM_ID,
    PCI_SUBSYSTEM_VENDOR_ID, PCI_VENDOR_ID, PCI_VENDOR_ID_PCI_SIG,
};
use crate::wire::bridge::BusNumbers;

/// `PCI_HEADER_TYPE` with the multi-function bit stripped.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum HeaderType {
    /// `PCI_HEADER_TYPE_NORMAL`: an endpoint, six BARs.
    Normal,
    /// `PCI_HEADER_TYPE_BRIDGE`: PCI-to-PCI bridge, two BARs and windows.
    Bridge,
    /// `PCI_HEADER_TYPE_CARDBUS`: CardBus bridge (not enumerated here).
    Cardbus,
    /// Anything else ("unknown header type, ignoring device").
    Unknown(u8),
}

impl HeaderType {
    /// From the register byte.
    #[must_use]
    pub const fn from_byte(b: u8) -> Self {
        match b & PCI_HEADER_TYPE_MASK {
            PCI_HEADER_TYPE_NORMAL => HeaderType::Normal,
            PCI_HEADER_TYPE_BRIDGE => HeaderType::Bridge,
            PCI_HEADER_TYPE_CARDBUS => HeaderType::Cardbus,
            t => HeaderType::Unknown(t),
        }
    }
    /// How many standard BARs the header has (`pci_read_bases()`'s
    /// `howmany`): 6, 2, 1 or 0.
    #[must_use]
    pub const fn bar_count(self) -> u8 {
        match self {
            HeaderType::Normal => 6,
            HeaderType::Bridge => 2,
            HeaderType::Cardbus => 1,
            HeaderType::Unknown(_) => 0,
        }
    }
    /// The code.
    #[must_use]
    pub const fn code(self) -> u8 {
        match self {
            HeaderType::Normal => PCI_HEADER_TYPE_NORMAL,
            HeaderType::Bridge => PCI_HEADER_TYPE_BRIDGE,
            HeaderType::Cardbus => PCI_HEADER_TYPE_CARDBUS,
            HeaderType::Unknown(t) => t,
        }
    }
}

/// `pci_bus_generic_read_dev_vendor_id()`'s junk test on the vendor/device
/// dword: `~0`, `0`, `0x0000ffff` and `0xffff0000` all mean "empty slot".
#[inline]
#[must_use]
pub const fn is_present(vendor_dword: u32) -> bool {
    !(vendor_dword == PCI_ERROR_RESPONSE
        || vendor_dword == 0
        || vendor_dword == 0x0000_ffff
        || vendor_dword == 0xffff_0000)
}

/// `pci_bus_rrs_vendor_id()`: a Configuration Request Retry Status
/// completion made visible as vendor id `0x0001` (`PCI_VENDOR_ID_PCI_SIG`).
#[inline]
#[must_use]
pub const fn is_rrs(vendor_dword: u32) -> bool {
    (vendor_dword & 0xffff) == PCI_VENDOR_ID_PCI_SIG as u32
}

/// The common header as `pci_setup_device()` reads it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// Vendor and device id.
    pub id: PciId,
    /// `PCI_COMMAND`.
    pub command: u16,
    /// `PCI_STATUS`.
    pub status: u16,
    /// `PCI_REVISION_ID`.
    pub revision: u8,
    /// The 24-bit class code (`dev->class`).
    pub class: u32,
    /// `PCI_HEADER_TYPE` without the MFD bit.
    pub header_type: HeaderType,
    /// `PCI_HEADER_TYPE_MFD`.
    pub multifunction: bool,
    /// `PCI_INTERRUPT_PIN` (0 = none, 1..=4 = INTA..INTD).
    pub interrupt_pin: u8,
    /// `PCI_INTERRUPT_LINE`.
    pub interrupt_line: u8,
    /// Type 0: `PCI_SUBSYSTEM_VENDOR_ID`/`PCI_SUBSYSTEM_ID`.
    pub subsystem: Option<PciId>,
    /// Type 1: the bus-number dword.
    pub buses: Option<BusNumbers>,
}

impl Header {
    /// Read the header of `cfg`. `None` when there is no function
    /// ([`is_present`] fails).
    pub fn read<C: PciConfig + ?Sized>(cfg: &C) -> Option<Self> {
        let id = cfg.read32(PCI_VENDOR_ID);
        if !is_present(id) {
            return None;
        }
        Some(Self::read_present(cfg, id))
    }

    /// Read the header knowing the vendor dword `id` is present.
    pub fn read_present<C: PciConfig + ?Sized>(cfg: &C, id: u32) -> Self {
        let class_rev = cfg.read32(PCI_CLASS_REVISION);
        let hdr = cfg.read8(PCI_HEADER_TYPE);
        let header_type = HeaderType::from_byte(hdr);
        let interrupt_pin = cfg.read8(PCI_INTERRUPT_PIN);
        let interrupt_line = if interrupt_pin != 0 {
            cfg.read8(PCI_INTERRUPT_LINE)
        } else {
            0
        };
        Self {
            id: PciId::new(id as u16, (id >> 16) as u16),
            command: cfg.read16(PCI_COMMAND),
            status: cfg.read16(PCI_STATUS),
            revision: class_rev as u8,
            class: class_rev >> 8,
            header_type,
            multifunction: hdr & PCI_HEADER_TYPE_MFD != 0,
            interrupt_pin,
            interrupt_line,
            subsystem: match header_type {
                HeaderType::Normal => Some(PciId::new(
                    cfg.read16(PCI_SUBSYSTEM_VENDOR_ID),
                    cfg.read16(PCI_SUBSYSTEM_ID),
                )),
                _ => None,
            },
            buses: match header_type {
                HeaderType::Bridge => Some(BusNumbers::decode(cfg.read32(PCI_PRIMARY_BUS))),
                _ => None,
            },
        }
    }

    /// Base class and sub-class (`dev->class >> 8`).
    #[must_use]
    pub const fn class16(&self) -> u16 {
        (self.class >> 8) as u16
    }
    /// Base class.
    #[must_use]
    pub const fn base_class(&self) -> u8 {
        (self.class >> 16) as u8
    }
    /// Sub-class.
    #[must_use]
    pub const fn sub_class(&self) -> u8 {
        (self.class >> 8) as u8
    }
    /// Programming interface.
    #[must_use]
    pub const fn prog_if(&self) -> u8 {
        self.class as u8
    }
    /// `pci_setup_device()`'s "class doesn't match header type" test: a
    /// type 0 header with the PCI bridge class, or a CardBus header
    /// without the CardBus class, is "bad" and Linux resets its class to
    /// `PCI_CLASS_NOT_DEFINED`.
    #[must_use]
    pub const fn class_matches_header(&self) -> bool {
        use crate::regs::{PCI_CLASS_BRIDGE_CARDBUS, PCI_CLASS_BRIDGE_PCI};
        match self.header_type {
            HeaderType::Normal => self.class16() != PCI_CLASS_BRIDGE_PCI,
            HeaderType::Cardbus => self.class16() == PCI_CLASS_BRIDGE_CARDBUS,
            _ => true,
        }
    }
    /// A type 1 bridge with programming interface 1 is subtractive
    /// decoding (`dev->transparent`).
    #[must_use]
    pub const fn is_transparent(&self) -> bool {
        matches!(self.header_type, HeaderType::Bridge) && self.prog_if() == 1
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::ArrayMmio;

    #[test]
    fn presence_tests() {
        assert!(!is_present(u32::MAX));
        assert!(!is_present(0));
        assert!(!is_present(0x0000_ffff));
        assert!(!is_present(0xffff_0000));
        assert!(is_present(0x10d3_8086));
        assert!(is_rrs(0xffff_0001));
        assert!(!is_rrs(0x10d3_8086));
        assert_eq!(HeaderType::from_byte(0x81), HeaderType::Bridge);
        assert_eq!(HeaderType::from_byte(0x02).bar_count(), 1);
        assert_eq!(HeaderType::from_byte(0x05), HeaderType::Unknown(5));
        assert_eq!(HeaderType::Unknown(5).bar_count(), 0);
        assert_eq!(HeaderType::Bridge.code(), 1);
    }

    #[test]
    fn reads_type0_and_type1() {
        let c = ArrayMmio::<64>::new();
        assert_eq!(Header::read(&c), None);
        c.write32(0x00, 0x10d3_8086);
        c.write32(0x08, 0x0200_0001);
        c.write8(0x0e, 0x80);
        c.write8(0x3d, 1);
        c.write8(0x3c, 11);
        c.write16(0x2c, 0x8086);
        c.write16(0x2e, 0x0001);
        c.write16(0x04, 0x0406);
        let h = Header::read(&c).unwrap();
        assert_eq!(h.id, PciId::new(0x8086, 0x10d3));
        assert_eq!(h.class, 0x0002_0000);
        assert_eq!(h.class16(), 0x0200);
        assert_eq!(h.base_class(), 2);
        assert_eq!(h.sub_class(), 0);
        assert_eq!(h.prog_if(), 0);
        assert_eq!(h.revision, 1);
        assert_eq!(h.header_type, HeaderType::Normal);
        assert!(h.multifunction);
        assert_eq!(h.interrupt_pin, 1);
        assert_eq!(h.interrupt_line, 11);
        assert_eq!(h.subsystem, Some(PciId::new(0x8086, 1)));
        assert_eq!(h.buses, None);
        assert_eq!(h.command, 0x0406);
        assert!(h.class_matches_header());
        assert!(!h.is_transparent());
        // A bridge.
        let b = ArrayMmio::<64>::new();
        b.write32(0x00, 0x000c_1b36);
        b.write32(0x08, 0x0604_0100);
        b.write8(0x0e, 0x01);
        b.write32(0x18, 0x0003_0100);
        let h = Header::read(&b).unwrap();
        assert_eq!(h.header_type, HeaderType::Bridge);
        assert!(!h.multifunction);
        assert_eq!(h.interrupt_line, 0);
        assert_eq!(h.subsystem, None);
        assert_eq!(h.buses.unwrap().secondary, 1);
        assert_eq!(h.buses.unwrap().subordinate, 3);
        assert!(h.is_transparent());
        // Class/header mismatch.
        let m = ArrayMmio::<64>::new();
        m.write32(0x00, 0x0001_1234);
        m.write32(0x08, 0x0604_0000);
        assert!(!Header::read(&m).unwrap().class_matches_header());
        m.write8(0x0e, 0x02);
        assert!(!Header::read(&m).unwrap().class_matches_header());
        m.write32(0x08, 0x0607_0000);
        assert!(Header::read(&m).unwrap().class_matches_header());
    }
}
