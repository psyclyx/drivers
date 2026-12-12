//! Linux's device table as data: `pqi_pci_id_table[]`.
//!
//! Every row is the same function, device `0x028f` of
//! `PCI_VENDOR_ID_ADAPTEC2`, under one of 275 OEM subsystem ids, followed
//! by a wildcard row that binds any other subsystem. Nothing in the
//! driver changes with the row: Linux only warns about a wildcard match,
//! and refuses it under the `disable_device_id_wildcards` module
//! parameter ([`Board::wildcard`], [`board_for`]'s `wildcards`). The
//! per-controller differences Linux acts on are discovered at run time
//! (SIS properties, PQI capability, firmware features) and live in
//! [`crate::ctrl::Detected`].

use hw::pci::vendor;
use hw::{PciId, PciKey};

/// `PCI_VENDOR_ID_ADAPTEC2`.
pub const ADAPTEC2: u16 = 0x9005;
/// `PCI_VENDOR_ID_ADVANTECH`.
pub const ADVANTECH: u16 = 0x13fe;
/// The one device id of the table.
pub const DEVICE_ID: u16 = 0x028f;
/// The function `pqi_pci_id_table[]` binds.
pub const PQI: PciId = PciId::new(ADAPTEC2, DEVICE_ID);

/// The row a function matched.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Board {
    /// The subsystem id (the function's own, even for the wildcard row).
    pub subsystem: PciId,
    /// Matched through the `PCI_ANY_ID` row ("controller device ID
    /// matched using wildcards").
    pub wildcard: bool,
}

/// `pqi_pci_probe()`'s table match: the row for `key`, or `None` if
/// Linux would not bind it. With `wildcards` false (the
/// `disable_device_id_wildcards` parameter) only listed subsystems bind.
#[must_use]
pub fn board_for(key: PciKey, wildcards: bool) -> Option<Board> {
    if key.id != PQI {
        return None;
    }
    let listed = SUBSYSTEMS.contains(&key.subsystem);
    if !listed && !wildcards {
        return None;
    }
    Some(Board {
        subsystem: key.subsystem,
        wildcard: !listed,
    })
}

/// The subsystem rows of `pqi_pci_id_table[]` (every row is device
/// `0x028f` of `PCI_VENDOR_ID_ADAPTEC2`), in Linux order.
pub const SUBSYSTEMS: [PciId; 275] = [
    PciId::new(0x105b, 0x1211),
    PciId::new(0x105b, 0x1321),
    PciId::new(0x152d, 0x8a22),
    PciId::new(0x152d, 0x8a23),
    PciId::new(0x152d, 0x8a24),
    PciId::new(0x152d, 0x8a36),
    PciId::new(0x152d, 0x8a37),
    PciId::new(0x193d, 0x0462),
    PciId::new(0x193d, 0x1104),
    PciId::new(0x193d, 0x1105),
    PciId::new(0x193d, 0x1106),
    PciId::new(0x193d, 0x1107),
    PciId::new(0x193d, 0x1108),
    PciId::new(0x193d, 0x1109),
    PciId::new(0x193d, 0x110b),
    PciId::new(0x193d, 0x1110),
    PciId::new(0x193d, 0x8460),
    PciId::new(0x193d, 0x8461),
    PciId::new(0x193d, 0x8462),
    PciId::new(0x193d, 0xc460),
    PciId::new(0x193d, 0xc461),
    PciId::new(0x193d, 0xf460),
    PciId::new(0x193d, 0xf461),
    PciId::new(0x1bd4, 0x0045),
    PciId::new(0x1bd4, 0x0046),
    PciId::new(0x1bd4, 0x0047),
    PciId::new(0x1bd4, 0x0048),
    PciId::new(0x1bd4, 0x004a),
    PciId::new(0x1bd4, 0x004b),
    PciId::new(0x1bd4, 0x004c),
    PciId::new(0x1bd4, 0x004f),
    PciId::new(0x1bd4, 0x0051),
    PciId::new(0x1bd4, 0x0052),
    PciId::new(0x1bd4, 0x0053),
    PciId::new(0x1bd4, 0x0054),
    PciId::new(0x1bd4, 0x006b),
    PciId::new(0x1bd4, 0x006c),
    PciId::new(0x1bd4, 0x006d),
    PciId::new(0x1bd4, 0x006f),
    PciId::new(0x1bd4, 0x0070),
    PciId::new(0x1bd4, 0x0071),
    PciId::new(0x1bd4, 0x0072),
    PciId::new(0x1bd4, 0x0086),
    PciId::new(0x1bd4, 0x0087),
    PciId::new(0x1bd4, 0x0088),
    PciId::new(0x1bd4, 0x0089),
    PciId::new(0x1bd4, 0x00a3),
    PciId::new(0x1ff9, 0x00a1),
    PciId::new(0x1f3a, 0x0104),
    PciId::new(0x19e5, 0xd227),
    PciId::new(0x19e5, 0xd228),
    PciId::new(0x19e5, 0xd229),
    PciId::new(0x19e5, 0xd22a),
    PciId::new(0x19e5, 0xd22b),
    PciId::new(0x19e5, 0xd22c),
    PciId::new(ADAPTEC2, 0x0110),
    PciId::new(ADAPTEC2, 0x0608),
    PciId::new(ADAPTEC2, 0x0659),
    PciId::new(ADAPTEC2, 0x0800),
    PciId::new(ADAPTEC2, 0x0801),
    PciId::new(ADAPTEC2, 0x0802),
    PciId::new(ADAPTEC2, 0x0803),
    PciId::new(ADAPTEC2, 0x0804),
    PciId::new(ADAPTEC2, 0x0805),
    PciId::new(ADAPTEC2, 0x0806),
    PciId::new(ADAPTEC2, 0x0807),
    PciId::new(ADAPTEC2, 0x0808),
    PciId::new(ADAPTEC2, 0x0809),
    PciId::new(ADAPTEC2, 0x080a),
    PciId::new(ADAPTEC2, 0x0900),
    PciId::new(ADAPTEC2, 0x0901),
    PciId::new(ADAPTEC2, 0x0902),
    PciId::new(ADAPTEC2, 0x0903),
    PciId::new(ADAPTEC2, 0x0904),
    PciId::new(ADAPTEC2, 0x0905),
    PciId::new(ADAPTEC2, 0x0906),
    PciId::new(ADAPTEC2, 0x0907),
    PciId::new(ADAPTEC2, 0x0908),
    PciId::new(ADAPTEC2, 0x090a),
    PciId::new(ADAPTEC2, 0x1200),
    PciId::new(ADAPTEC2, 0x1201),
    PciId::new(ADAPTEC2, 0x1202),
    PciId::new(ADAPTEC2, 0x1280),
    PciId::new(ADAPTEC2, 0x1281),
    PciId::new(ADAPTEC2, 0x1282),
    PciId::new(ADAPTEC2, 0x1300),
    PciId::new(ADAPTEC2, 0x1301),
    PciId::new(ADAPTEC2, 0x1302),
    PciId::new(ADAPTEC2, 0x1303),
    PciId::new(ADAPTEC2, 0x1304),
    PciId::new(ADAPTEC2, 0x1380),
    PciId::new(ADAPTEC2, 0x1400),
    PciId::new(ADAPTEC2, 0x1402),
    PciId::new(ADAPTEC2, 0x1410),
    PciId::new(ADAPTEC2, 0x1411),
    PciId::new(ADAPTEC2, 0x1412),
    PciId::new(ADAPTEC2, 0x1420),
    PciId::new(ADAPTEC2, 0x1430),
    PciId::new(ADAPTEC2, 0x1440),
    PciId::new(ADAPTEC2, 0x1441),
    PciId::new(ADAPTEC2, 0x1450),
    PciId::new(ADAPTEC2, 0x1452),
    PciId::new(ADAPTEC2, 0x1460),
    PciId::new(ADAPTEC2, 0x1461),
    PciId::new(ADAPTEC2, 0x1462),
    PciId::new(ADAPTEC2, 0x1463),
    PciId::new(ADAPTEC2, 0x1470),
    PciId::new(ADAPTEC2, 0x1471),
    PciId::new(ADAPTEC2, 0x1472),
    PciId::new(ADAPTEC2, 0x1473),
    PciId::new(ADAPTEC2, 0x1474),
    PciId::new(ADAPTEC2, 0x1475),
    PciId::new(ADAPTEC2, 0x1480),
    PciId::new(ADAPTEC2, 0x1490),
    PciId::new(ADAPTEC2, 0x1491),
    PciId::new(ADAPTEC2, 0x14a0),
    PciId::new(ADAPTEC2, 0x14a1),
    PciId::new(ADAPTEC2, 0x14a2),
    PciId::new(ADAPTEC2, 0x14a4),
    PciId::new(ADAPTEC2, 0x14a5),
    PciId::new(ADAPTEC2, 0x14a6),
    PciId::new(ADAPTEC2, 0x14b0),
    PciId::new(ADAPTEC2, 0x14b1),
    PciId::new(ADAPTEC2, 0x14c0),
    PciId::new(ADAPTEC2, 0x14c1),
    PciId::new(ADAPTEC2, 0x14c2),
    PciId::new(ADAPTEC2, 0x14c3),
    PciId::new(ADAPTEC2, 0x14c4),
    PciId::new(ADAPTEC2, 0x14d0),
    PciId::new(ADAPTEC2, 0x14e0),
    PciId::new(ADAPTEC2, 0x14f0),
    PciId::new(0x207d, 0x4044),
    PciId::new(0x207d, 0x4054),
    PciId::new(0x207d, 0x4084),
    PciId::new(0x207d, 0x4094),
    PciId::new(0x207d, 0x4140),
    PciId::new(0x207d, 0x4240),
    PciId::new(0x207d, 0x4246),
    PciId::new(0x207d, 0x4256),
    PciId::new(0x207d, 0x4356),
    PciId::new(0x207d, 0x4840),
    PciId::new(0x207d, 0x4940),
    PciId::new(0x207d, 0x4a46),
    PciId::new(ADVANTECH, 0x8312),
    PciId::new(vendor::DELL, 0x1fe0),
    PciId::new(vendor::HP, 0x0600),
    PciId::new(vendor::HP, 0x0601),
    PciId::new(vendor::HP, 0x0602),
    PciId::new(vendor::HP, 0x0603),
    PciId::new(vendor::HP, 0x0609),
    PciId::new(vendor::HP, 0x0650),
    PciId::new(vendor::HP, 0x0651),
    PciId::new(vendor::HP, 0x0652),
    PciId::new(vendor::HP, 0x0653),
    PciId::new(vendor::HP, 0x0654),
    PciId::new(vendor::HP, 0x0655),
    PciId::new(vendor::HP, 0x0700),
    PciId::new(vendor::HP, 0x0701),
    PciId::new(vendor::HP, 0x1001),
    PciId::new(vendor::HP, 0x1002),
    PciId::new(vendor::HP, 0x1100),
    PciId::new(vendor::HP, 0x1101),
    PciId::new(0x1590, 0x0294),
    PciId::new(0x1590, 0x02db),
    PciId::new(0x1590, 0x02dc),
    PciId::new(0x1590, 0x032e),
    PciId::new(0x1590, 0x036f),
    PciId::new(0x1590, 0x0381),
    PciId::new(0x1590, 0x0382),
    PciId::new(0x1590, 0x0383),
    PciId::new(0x1d8d, 0x0800),
    PciId::new(0x1d8d, 0x0908),
    PciId::new(0x1d8d, 0x0806),
    PciId::new(0x1d8d, 0x0916),
    PciId::new(vendor::GIGABYTE, 0x1000),
    PciId::new(0x1dfc, 0x3161),
    PciId::new(0x1f0c, 0x3161),
    PciId::new(0x1cf2, 0x0804),
    PciId::new(0x1cf2, 0x0805),
    PciId::new(0x1cf2, 0x0806),
    PciId::new(0x1cf2, 0x5445),
    PciId::new(0x1cf2, 0x5446),
    PciId::new(0x1cf2, 0x5447),
    PciId::new(0x1cf2, 0x5449),
    PciId::new(0x1cf2, 0x544a),
    PciId::new(0x1cf2, 0x544b),
    PciId::new(0x1cf2, 0x544d),
    PciId::new(0x1cf2, 0x544e),
    PciId::new(0x1cf2, 0x544f),
    PciId::new(0x1cf2, 0x5451),
    PciId::new(0x1cf2, 0x5452),
    PciId::new(0x1cf2, 0x5453),
    PciId::new(0x1cf2, 0x54da),
    PciId::new(0x1cf2, 0x54db),
    PciId::new(0x1cf2, 0x54dc),
    PciId::new(0x1cf2, 0x0b27),
    PciId::new(0x1cf2, 0x0b29),
    PciId::new(0x1cf2, 0x0b45),
    PciId::new(0x1cc4, 0x0101),
    PciId::new(0x1cc4, 0x0201),
    PciId::new(0x1018, 0x8238),
    PciId::new(0x1f3f, 0x0610),
    PciId::new(0x1f3f, 0x0670),
    PciId::new(vendor::LENOVO, 0x0220),
    PciId::new(vendor::LENOVO, 0x0221),
    PciId::new(vendor::LENOVO, 0x0222),
    PciId::new(vendor::LENOVO, 0x0223),
    PciId::new(vendor::LENOVO, 0x0224),
    PciId::new(vendor::LENOVO, 0x0225),
    PciId::new(vendor::LENOVO, 0x0520),
    PciId::new(vendor::LENOVO, 0x0521),
    PciId::new(vendor::LENOVO, 0x0522),
    PciId::new(vendor::LENOVO, 0x0620),
    PciId::new(vendor::LENOVO, 0x0621),
    PciId::new(vendor::LENOVO, 0x0622),
    PciId::new(vendor::LENOVO, 0x0623),
    PciId::new(vendor::LENOVO, 0x0624),
    PciId::new(vendor::LENOVO, 0x0625),
    PciId::new(vendor::LENOVO, 0x0626),
    PciId::new(vendor::LENOVO, 0x0627),
    PciId::new(vendor::LENOVO, 0x0628),
    PciId::new(0x1014, 0x0718),
    PciId::new(0x1137, 0x02f8),
    PciId::new(0x1137, 0x02f9),
    PciId::new(0x1137, 0x02fa),
    PciId::new(0x1137, 0x02fe),
    PciId::new(0x1137, 0x02ff),
    PciId::new(0x1137, 0x0300),
    PciId::new(0x1ded, 0x3301),
    PciId::new(0x1ff9, 0x0045),
    PciId::new(0x1ff9, 0x0046),
    PciId::new(0x1ff9, 0x0047),
    PciId::new(0x1ff9, 0x0048),
    PciId::new(0x1ff9, 0x004a),
    PciId::new(0x1ff9, 0x004b),
    PciId::new(0x1ff9, 0x004c),
    PciId::new(0x1ff9, 0x004f),
    PciId::new(0x1ff9, 0x0051),
    PciId::new(0x1ff9, 0x0052),
    PciId::new(0x1ff9, 0x0053),
    PciId::new(0x1ff9, 0x0054),
    PciId::new(0x1ff9, 0x006b),
    PciId::new(0x1ff9, 0x006c),
    PciId::new(0x1ff9, 0x006d),
    PciId::new(0x1ff9, 0x006f),
    PciId::new(0x1ff9, 0x0070),
    PciId::new(0x1ff9, 0x0071),
    PciId::new(0x1ff9, 0x0072),
    PciId::new(0x1ff9, 0x0086),
    PciId::new(0x1ff9, 0x0087),
    PciId::new(0x1ff9, 0x0088),
    PciId::new(0x1ff9, 0x0089),
    PciId::new(0x1e93, 0x1000),
    PciId::new(0x1e93, 0x1001),
    PciId::new(0x1e93, 0x1002),
    PciId::new(0x1e93, 0x1005),
    PciId::new(0x1f51, 0x1001),
    PciId::new(0x1f51, 0x1002),
    PciId::new(0x1f51, 0x1003),
    PciId::new(0x1f51, 0x1004),
    PciId::new(0x1f51, 0x1005),
    PciId::new(0x1f51, 0x1006),
    PciId::new(0x1f51, 0x1007),
    PciId::new(0x1f51, 0x1008),
    PciId::new(0x1f51, 0x1009),
    PciId::new(0x1f51, 0x100a),
    PciId::new(0x1f51, 0x100b),
    PciId::new(0x1f51, 0x100e),
    PciId::new(0x1f51, 0x100f),
    PciId::new(0x1f51, 0x1010),
    PciId::new(0x1f51, 0x1011),
    PciId::new(0x1f51, 0x1043),
    PciId::new(0x1f51, 0x1044),
    PciId::new(0x1f51, 0x1045),
    PciId::new(0x1ff9, 0x00a3),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_binds_listed_and_wildcard() {
        let key = |s| PciKey::new(PQI).with_subsystem(s);
        let hp = PciId::new(vendor::HP, 0x0600);
        assert!(SUBSYSTEMS.contains(&hp));
        assert_eq!(
            board_for(key(hp), false),
            Some(Board {
                subsystem: hp,
                wildcard: false
            })
        );
        let other = PciId::new(0x1234, 0x5678);
        assert_eq!(board_for(key(other), true).map(|b| b.wildcard), Some(true));
        assert_eq!(board_for(key(other), false), None);
        assert_eq!(
            board_for(PciKey::new(PciId::new(ADAPTEC2, 0x0285)), true),
            None
        );
        assert_eq!(SUBSYSTEMS.len(), 275);
        assert_eq!(SUBSYSTEMS[0], PciId::new(0x105b, 0x1211));
    }
}
