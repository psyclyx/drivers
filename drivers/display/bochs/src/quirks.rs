//! `bochs_pci_tbl[]`: the PCI functions `bochs-drm` binds and the
//! `enum bochs_types` each row carries.
//!
//! Linux records the type and never branches on it; it is kept so a
//! caller can report what it found and so the table reads the same here.

use hw::pci::vendor::REDHAT_QUMRANET;
use hw::{PciId, PciKey};

/// `enum bochs_types`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BochsType {
    /// `BOCHS_QEMU_STDVGA`: `1234:1111` with QEMU's subsystem id.
    QemuStdvga,
    /// `BOCHS_SIMICS`: `4321:1111`.
    Simics,
    /// `BOCHS_UNKNOWN`: `1234:1111` with any other subsystem (real Bochs,
    /// other hypervisors).
    Unknown,
}

/// The Bochs/QEMU display vendor id (`0x1234`, unregistered).
pub const VENDOR_BOCHS: u16 = 0x1234;
/// Simics' vendor id.
pub const VENDOR_SIMICS: u16 = 0x4321;
/// The DISPI display device id (`VGA`, `secondary-vga`, `bochs-display`).
pub const DEVICE_BOCHS_DISPLAY: u16 = 0x1111;
/// `PCI_SUBDEVICE_ID_QEMU`.
pub const PCI_SUBDEVICE_ID_QEMU: u16 = 0x1100;

/// One row of `bochs_pci_tbl`: an id, a subsystem (`None` is
/// `PCI_ANY_ID`), the type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciRow {
    /// Vendor and device.
    pub id: PciId,
    /// Subsystem vendor and device, or any.
    pub subsystem: Option<PciId>,
    /// `driver_data`.
    pub kind: BochsType,
}

/// `bochs_pci_tbl[]`, in Linux's order (first match wins).
pub const BOCHS_PCI_TBL: [PciRow; 3] = [
    PciRow {
        id: PciId::new(VENDOR_BOCHS, DEVICE_BOCHS_DISPLAY),
        subsystem: Some(PciId::new(REDHAT_QUMRANET, PCI_SUBDEVICE_ID_QEMU)),
        kind: BochsType::QemuStdvga,
    },
    PciRow {
        id: PciId::new(VENDOR_BOCHS, DEVICE_BOCHS_DISPLAY),
        subsystem: None,
        kind: BochsType::Unknown,
    },
    PciRow {
        id: PciId::new(VENDOR_SIMICS, DEVICE_BOCHS_DISPLAY),
        subsystem: None,
        kind: BochsType::Simics,
    },
];

/// `pci_match_id(bochs_pci_tbl, dev)`: the type of the first matching
/// row, `None` when `bochs-drm` would not bind.
#[must_use]
pub const fn board_for(key: PciKey) -> Option<BochsType> {
    let (id, subsystem) = (key.id, key.subsystem);
    let mut i = 0;
    while i < BOCHS_PCI_TBL.len() {
        let row = &BOCHS_PCI_TBL[i];
        let sub_ok = match row.subsystem {
            None => true,
            Some(s) => s.vendor == subsystem.vendor && s.device == subsystem.device,
        };
        if row.id.vendor == id.vendor && row.id.device == id.device && sub_ok {
            return Some(row.kind);
        }
        i += 1;
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    fn key(vendor: u16, device: u16, sub: PciId) -> PciKey {
        PciKey::new(PciId::new(vendor, device)).with_subsystem(sub)
    }

    #[test]
    fn table_rows() {
        let qemu_sub = PciId::new(0x1af4, 0x1100);
        assert_eq!(
            board_for(key(0x1234, 0x1111, qemu_sub)),
            Some(BochsType::QemuStdvga)
        );
        assert_eq!(
            board_for(key(0x1234, 0x1111, PciId::new(0, 0))),
            Some(BochsType::Unknown)
        );
        assert_eq!(
            board_for(key(0x4321, 0x1111, qemu_sub)),
            Some(BochsType::Simics)
        );
        assert_eq!(board_for(key(0x1b36, 0x0100, qemu_sub)), None);
        assert_eq!(board_for(key(0x1234, 0x1112, qemu_sub)), None);
    }
}
