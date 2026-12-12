//! The PCI device tables (`mt7921_pci_device_table`,
//! `mt7915_pci_device_table`) keyed on [`PciKey`], resolved once at
//! attach to a [`Chip`] row ([`board_for`]). Run-time findings (the chip
//! id register naming an MT7920 behind an MT7961 id) are
//! [`Detected`](crate::ctrl::Detected), never a changed row.
//!
//! The MT7925/MT7927/MT7928 ids (`mt7925_pci_device_table`) are not bound:
//! their connac3 command framing is not implemented here.

use hw::pci::{PciKey, vendor};

use crate::chip::{Chip, MT7902, MT7915, MT7916, MT7920, MT7921, MT7922};

/// `(vendor, device, row)`.
pub const PCI_TABLE: &[(u16, u16, &Chip)] = &[
    // mt7921_pci_device_table
    (vendor::MEDIATEK, 0x7961, &MT7921),
    (vendor::MEDIATEK, 0x7922, &MT7922),
    (vendor::ITTIM, 0x7922, &MT7922),
    (vendor::MEDIATEK, 0x0608, &MT7921),
    (vendor::MEDIATEK, 0x0616, &MT7922),
    (vendor::MEDIATEK, 0x7920, &MT7920),
    (vendor::MEDIATEK, 0x7902, &MT7902),
    // mt7915_pci_device_table
    (vendor::MEDIATEK, 0x7915, &MT7915),
    (vendor::MEDIATEK, 0x7906, &MT7916),
];

/// The row Linux's tables bind `key` to; `None` when no table does.
#[must_use]
pub fn board_for(key: PciKey) -> Option<&'static Chip> {
    PCI_TABLE
        .iter()
        .find(|(v, d, _)| key.id.vendor == *v && key.id.device == *d)
        .map(|(_, _, c)| *c)
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn table() {
        let k = |v, d| PciKey::new(PciId::new(v, d));
        assert_eq!(
            board_for(k(vendor::MEDIATEK, 0x0608)).unwrap().name,
            "mt7921"
        );
        assert_eq!(board_for(k(vendor::ITTIM, 0x7922)).unwrap().name, "mt7922");
        assert_eq!(
            board_for(k(vendor::MEDIATEK, 0x7906)).unwrap().name,
            "mt7916"
        );
        assert!(board_for(k(vendor::MEDIATEK, 0x7925)).is_none());
        assert!(board_for(k(vendor::INTEL, 0x7961)).is_none());
    }
}
