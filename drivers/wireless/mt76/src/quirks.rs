//! The PCI device tables (`mt7921_pci_device_table`,
//! `mt7915_pci_device_table`) keyed on [`PciKey`], resolved once at
//! attach to a [`Chip`] row ([`board_for`]). Run-time findings (the chip
//! id register naming an MT7920 behind an MT7961 id) are
//! [`Detected`](crate::ctrl::Detected), never a changed row.
//!
//! `mt7925_pci_device_table`'s MT7925 ids are bound; its MT7927/MT7928
//! ids (`0x7927`, `0x6639`, `0x0738`, `0x7928`, `0x7935`) are not: their
//! semaphore-based subsystem reset, DMA layouts and CB patch are not
//! implemented here. The second PCIe function of a dual-band MT7915/MT7916
//! (`mt7915_hif_device_table`: `0x7916`, `0x790a`) is not a device of its
//! own: [`is_hif2`] names it, and the caller hands its BAR to
//! [`Controller::pair_hif2`](crate::Controller::pair_hif2).

use hw::pci::{PciKey, vendor};

use crate::chip::{Chip, MT7902, MT7915, MT7916, MT7920, MT7921, MT7922, MT7925, MT7927, MT7928};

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
    // mt7925_pci_device_table
    (vendor::MEDIATEK, 0x7925, &MT7925),
    (vendor::MEDIATEK, 0x0717, &MT7925),
    (vendor::MEDIATEK, 0x7927, &MT7927),
    (vendor::MEDIATEK, 0x6639, &MT7927),
    (vendor::MEDIATEK, 0x0738, &MT7927),
    (vendor::MEDIATEK, 0x7928, &MT7928),
    (vendor::MEDIATEK, 0x7935, &MT7928),
];

/// `mt7915_hif_device_table`: the second PCIe function of a dual-band
/// MT7915 (`0x7916`) or MT7916 (`0x790a`).
pub const HIF2_TABLE: &[(u16, u16)] = &[(vendor::MEDIATEK, 0x7916), (vendor::MEDIATEK, 0x790a)];

/// Is `key` a second PCIe function (`mt7915_pci_hif2_probe()`)?
#[must_use]
pub fn is_hif2(key: PciKey) -> bool {
    HIF2_TABLE
        .iter()
        .any(|(v, d)| key.id.vendor == *v && key.id.device == *d)
}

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
        assert_eq!(
            board_for(k(vendor::MEDIATEK, 0x0717)).unwrap().name,
            "mt7925"
        );
        assert_eq!(
            board_for(k(vendor::MEDIATEK, 0x6639)).unwrap().name,
            "mt7927"
        );
        assert_eq!(
            board_for(k(vendor::MEDIATEK, 0x7935)).unwrap().name,
            "mt7928"
        );
        assert!(board_for(k(vendor::MEDIATEK, 0x7916)).is_none());
        assert!(is_hif2(k(vendor::MEDIATEK, 0x790a)));
        assert!(board_for(k(vendor::INTEL, 0x7961)).is_none());
    }
}
