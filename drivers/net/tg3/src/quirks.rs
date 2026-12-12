//! Device identity keyed on the PCI id: Linux `tg3_pci_tbl` (which
//! functions the driver binds, and its `driver_data` flags) and
//! `subsys_id_to_phy_id` (boards whose bootcode does not say which PHY
//! they carry). Everything about the silicon keys on the chip revision
//! instead ([`crate::chip`]).

use hw::pci::{PciKey, vendor};
use hw::{PciId, flags};

flags! {
    /// `tg3_pci_tbl` `driver_data`, bit-compatible with Linux.
    pub struct Quirks(u32) {
        /// `TG3_DRV_DATA_FLAG_10_100_ONLY`: the board's PHY does 10/100 only.
        TEN_100_ONLY = 0, "TG3_DRV_DATA_FLAG_10_100_ONLY";
        /// `TG3_DRV_DATA_FLAG_5705_10_100`: on a 5705, honour `TEN_100_ONLY`.
        F5705_10_100 = 1, "TG3_DRV_DATA_FLAG_5705_10_100";
    }
}

/// PCI vendor ids `tg3_pci_tbl` uses that `hw::pci::vendor` does not name.
pub mod vendor_ids {
    /// `PCI_VENDOR_ID_SYSKONNECT`.
    pub const SYSKONNECT: u16 = 0x1148;
    /// `PCI_VENDOR_ID_ALTIMA`.
    pub const ALTIMA: u16 = 0x173b;
    /// `PCI_VENDOR_ID_3COM`.
    pub const COM3: u16 = 0x10b7;
    /// `PCI_VENDOR_ID_COMPAQ`.
    pub const COMPAQ: u16 = 0x0e11;
    /// `PCI_VENDOR_ID_ARIMA`.
    pub const ARIMA: u16 = 0x161f;
}

/// Broadcom Tigon3 device ids (`pci_ids.h` `PCI_DEVICE_ID_TIGON3_*`,
/// `tg3.h` `TG3PCI_DEVICE_TIGON3_*`).
#[allow(missing_docs)]
pub mod dev {
    pub const TIGON3_5700: u16 = 0x1644;
    pub const TIGON3_5701: u16 = 0x1645;
    pub const TIGON3_5702: u16 = 0x1646;
    pub const TIGON3_5703: u16 = 0x1647;
    pub const TIGON3_5704: u16 = 0x1648;
    pub const TIGON3_5704S_2: u16 = 0x1649;
    pub const TIGON3_5702FE: u16 = 0x164d;
    pub const TIGON3_5705: u16 = 0x1653;
    pub const TIGON3_5705_2: u16 = 0x1654;
    pub const TIGON3_5719: u16 = 0x1657;
    pub const TIGON3_5721: u16 = 0x1659;
    pub const TIGON3_5722: u16 = 0x165a;
    pub const TIGON3_5723: u16 = 0x165b;
    pub const TIGON3_5705M: u16 = 0x165d;
    pub const TIGON3_5705M_2: u16 = 0x165e;
    pub const TIGON3_5720: u16 = 0x165f;
    pub const TIGON3_5714: u16 = 0x1668;
    pub const TIGON3_5714S: u16 = 0x1669;
    pub const TIGON3_5780: u16 = 0x166a;
    pub const TIGON3_5780S: u16 = 0x166b;
    pub const TIGON3_5705F: u16 = 0x166e;
    pub const TIGON3_5754M: u16 = 0x1672;
    pub const TIGON3_5755M: u16 = 0x1673;
    pub const TIGON3_5756: u16 = 0x1674;
    pub const TIGON3_5750: u16 = 0x1676;
    pub const TIGON3_5751: u16 = 0x1677;
    pub const TIGON3_5715: u16 = 0x1678;
    pub const TIGON3_5715S: u16 = 0x1679;
    pub const TIGON3_5754: u16 = 0x167a;
    pub const TIGON3_5755: u16 = 0x167b;
    pub const TIGON3_5751M: u16 = 0x167d;
    pub const TIGON3_5751F: u16 = 0x167e;
    pub const TIGON3_5787F: u16 = 0x167f;
    pub const TIGON3_5761E: u16 = 0x1680;
    pub const TIGON3_5761: u16 = 0x1681;
    pub const TIGON3_5764: u16 = 0x1684;
    pub const TIGON3_5787M: u16 = 0x1693;
    pub const TIGON3_5782: u16 = 0x1696;
    pub const TIGON3_5784: u16 = 0x1698;
    pub const TIGON3_5786: u16 = 0x169a;
    pub const TIGON3_5787: u16 = 0x169b;
    pub const TIGON3_5788: u16 = 0x169c;
    pub const TIGON3_5789: u16 = 0x169d;
    pub const TIGON3_5702X: u16 = 0x16a6;
    pub const TIGON3_5703X: u16 = 0x16a7;
    pub const TIGON3_5704S: u16 = 0x16a8;
    pub const TIGON3_5702A3: u16 = 0x16c6;
    pub const TIGON3_5703A3: u16 = 0x16c7;
    pub const TIGON3_5781: u16 = 0x16dd;
    pub const TIGON3_5753: u16 = 0x16f7;
    pub const TIGON3_5753M: u16 = 0x16fd;
    pub const TIGON3_5753F: u16 = 0x16fe;
    pub const TIGON3_5901: u16 = 0x170d;
    pub const TIGON3_5901_2: u16 = 0x170e;
    pub const TIGON3_5906: u16 = 0x1712;
    pub const TIGON3_5906M: u16 = 0x1713;
    pub const TIGON3_5752: u16 = 0x1600;
    pub const TIGON3_5752M: u16 = 0x1601;
    pub const TIGON3_5761S: u16 = 0x1688;
    pub const TIGON3_5761SE: u16 = 0x1689;
    pub const TIGON3_57780: u16 = 0x1692;
    pub const TIGON3_57760: u16 = 0x1690;
    pub const TIGON3_57790: u16 = 0x1694;
    pub const TIGON3_57788: u16 = 0x1691;
    pub const TIGON3_5785_G: u16 = 0x1699;
    pub const TIGON3_5785_F: u16 = 0x16a0;
    pub const TIGON3_5717: u16 = 0x1655;
    pub const TIGON3_5717_C: u16 = 0x1665;
    pub const TIGON3_5718: u16 = 0x1656;
    pub const TIGON3_57781: u16 = 0x16b1;
    pub const TIGON3_57785: u16 = 0x16b5;
    pub const TIGON3_57761: u16 = 0x16b0;
    pub const TIGON3_57765: u16 = 0x16b4;
    pub const TIGON3_57791: u16 = 0x16b2;
    pub const TIGON3_57795: u16 = 0x16b6;
    pub const TIGON3_57762: u16 = 0x1682;
    pub const TIGON3_57766: u16 = 0x1686;
    pub const TIGON3_57786: u16 = 0x16b3;
    pub const TIGON3_57782: u16 = 0x16b7;
    pub const TIGON3_5762: u16 = 0x1687;
    pub const TIGON3_5725: u16 = 0x1643;
    pub const TIGON3_5727: u16 = 0x16f3;
    pub const TIGON3_57764: u16 = 0x1642;
    pub const TIGON3_57767: u16 = 0x1683;
    pub const TIGON3_57787: u16 = 0x1641;
    /// `PCI_DEVICE_ID_SYSKONNECT_9DXX`.
    pub const SYSKONNECT_9DXX: u16 = 0x4400;
    /// `PCI_DEVICE_ID_SYSKONNECT_9MXX`.
    pub const SYSKONNECT_9MXX: u16 = 0x4500;
    /// `PCI_DEVICE_ID_ALTIMA_AC1000`.
    pub const ALTIMA_AC1000: u16 = 0x03e8;
    /// `PCI_DEVICE_ID_ALTIMA_AC1001`.
    pub const ALTIMA_AC1001: u16 = 0x03e9;
    /// `PCI_DEVICE_ID_ALTIMA_AC9100`.
    pub const ALTIMA_AC9100: u16 = 0x03ea;
    /// `PCI_DEVICE_ID_ALTIMA_AC1003`.
    pub const ALTIMA_AC1003: u16 = 0x03eb;
    /// `PCI_DEVICE_ID_APPLE_TIGON3`.
    pub const APPLE_TIGON3: u16 = 0x1645;
    /// `TG3PCI_SUBDEVICE_ID_LENOVO_5787M`.
    pub const SUB_LENOVO_5787M: u16 = 0x3056;
    /// `TG3PCI_SUBDEVICE_ID_ACER_57780_A`.
    pub const SUB_ACER_57780_A: u16 = 0x0601;
    /// `TG3PCI_SUBDEVICE_ID_ACER_57780_B`.
    pub const SUB_ACER_57780_B: u16 = 0x0612;
    /// `TG3PCI_SUBDEVICE_ID_DELL_5762`.
    pub const SUB_DELL_5762: u16 = 0x07f0;
}

/// One `tg3_pci_tbl` row: a device (and optionally a subsystem) and its flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Row {
    /// Vendor and device.
    pub id: PciId,
    /// `PCI_DEVICE_SUB`'s subsystem, `None` for `PCI_DEVICE`.
    pub subsystem: Option<PciId>,
    /// `driver_data`.
    pub quirks: Quirks,
}

const fn d(device: u16) -> Row {
    Row {
        id: PciId::new(vendor::BROADCOM, device),
        subsystem: None,
        quirks: Quirks::NONE,
    }
}
const fn q(device: u16, quirks: Quirks) -> Row {
    Row {
        quirks,
        ..d(device)
    }
}
const fn sub(device: u16, sv: u16, sd: u16, quirks: Quirks) -> Row {
    Row {
        id: PciId::new(vendor::BROADCOM, device),
        subsystem: Some(PciId::new(sv, sd)),
        quirks,
    }
}
const fn other(vendor: u16, device: u16) -> Row {
    Row {
        id: PciId::new(vendor, device),
        subsystem: None,
        quirks: Quirks::NONE,
    }
}

const TEN_100: Quirks = Quirks::TEN_100_ONLY;
const TEN_100_5705: Quirks = Quirks::TEN_100_ONLY.with(Quirks::F5705_10_100);

/// `tg3_pci_tbl`, in Linux's order (more specific `PCI_DEVICE_SUB` rows
/// before the device's catch-all, as there).
pub const TG3_PCI_TBL: &[Row] = &[
    d(dev::TIGON3_5700),
    d(dev::TIGON3_5701),
    d(dev::TIGON3_5702),
    d(dev::TIGON3_5703),
    d(dev::TIGON3_5704),
    d(dev::TIGON3_5702FE),
    d(dev::TIGON3_5705),
    d(dev::TIGON3_5705_2),
    d(dev::TIGON3_5705M),
    d(dev::TIGON3_5705M_2),
    d(dev::TIGON3_5702X),
    d(dev::TIGON3_5703X),
    d(dev::TIGON3_5704S),
    d(dev::TIGON3_5702A3),
    d(dev::TIGON3_5703A3),
    d(dev::TIGON3_5782),
    d(dev::TIGON3_5788),
    d(dev::TIGON3_5789),
    q(dev::TIGON3_5901, TEN_100_5705),
    q(dev::TIGON3_5901_2, TEN_100_5705),
    d(dev::TIGON3_5704S_2),
    q(dev::TIGON3_5705F, TEN_100_5705),
    d(dev::TIGON3_5721),
    d(dev::TIGON3_5722),
    d(dev::TIGON3_5750),
    d(dev::TIGON3_5751),
    d(dev::TIGON3_5751M),
    q(dev::TIGON3_5751F, TEN_100),
    d(dev::TIGON3_5752),
    d(dev::TIGON3_5752M),
    d(dev::TIGON3_5753),
    d(dev::TIGON3_5753M),
    q(dev::TIGON3_5753F, TEN_100),
    d(dev::TIGON3_5754),
    d(dev::TIGON3_5754M),
    d(dev::TIGON3_5755),
    d(dev::TIGON3_5755M),
    d(dev::TIGON3_5756),
    d(dev::TIGON3_5786),
    d(dev::TIGON3_5787),
    sub(
        dev::TIGON3_5787M,
        vendor::LENOVO,
        dev::SUB_LENOVO_5787M,
        TEN_100,
    ),
    d(dev::TIGON3_5787M),
    q(dev::TIGON3_5787F, TEN_100),
    d(dev::TIGON3_5714),
    d(dev::TIGON3_5714S),
    d(dev::TIGON3_5715),
    d(dev::TIGON3_5715S),
    d(dev::TIGON3_5780),
    d(dev::TIGON3_5780S),
    d(dev::TIGON3_5781),
    d(dev::TIGON3_5906),
    d(dev::TIGON3_5906M),
    d(dev::TIGON3_5784),
    d(dev::TIGON3_5764),
    d(dev::TIGON3_5723),
    d(dev::TIGON3_5761),
    d(dev::TIGON3_5761E),
    d(dev::TIGON3_5761S),
    d(dev::TIGON3_5761SE),
    d(dev::TIGON3_5785_G),
    d(dev::TIGON3_5785_F),
    sub(
        dev::TIGON3_57780,
        vendor::AI,
        dev::SUB_ACER_57780_A,
        TEN_100,
    ),
    sub(
        dev::TIGON3_57780,
        vendor::AI,
        dev::SUB_ACER_57780_B,
        TEN_100,
    ),
    d(dev::TIGON3_57780),
    d(dev::TIGON3_57760),
    q(dev::TIGON3_57790, TEN_100),
    d(dev::TIGON3_57788),
    d(dev::TIGON3_5717),
    d(dev::TIGON3_5717_C),
    d(dev::TIGON3_5718),
    d(dev::TIGON3_57781),
    d(dev::TIGON3_57785),
    d(dev::TIGON3_57761),
    d(dev::TIGON3_57765),
    q(dev::TIGON3_57791, TEN_100),
    q(dev::TIGON3_57795, TEN_100),
    d(dev::TIGON3_5719),
    d(dev::TIGON3_5720),
    d(dev::TIGON3_57762),
    d(dev::TIGON3_57766),
    d(dev::TIGON3_5762),
    d(dev::TIGON3_5725),
    d(dev::TIGON3_5727),
    d(dev::TIGON3_57764),
    d(dev::TIGON3_57767),
    d(dev::TIGON3_57787),
    d(dev::TIGON3_57782),
    d(dev::TIGON3_57786),
    other(vendor_ids::SYSKONNECT, dev::SYSKONNECT_9DXX),
    other(vendor_ids::SYSKONNECT, dev::SYSKONNECT_9MXX),
    other(vendor_ids::ALTIMA, dev::ALTIMA_AC1000),
    other(vendor_ids::ALTIMA, dev::ALTIMA_AC1001),
    other(vendor_ids::ALTIMA, dev::ALTIMA_AC1003),
    other(vendor_ids::ALTIMA, dev::ALTIMA_AC9100),
    other(vendor::APPLE, dev::APPLE_TIGON3),
    // "Fujitsu 1000base-SX with BCM5703SKHB"
    other(0x10cf, 0x11a2),
];

/// The `tg3_pci_tbl` row `key` matches first, `None` when Linux would not bind.
#[must_use]
pub fn row_for(key: PciKey) -> Option<&'static Row> {
    TG3_PCI_TBL
        .iter()
        .find(|r| r.id == key.id && r.subsystem.is_none_or(|s| s == key.subsystem))
}

/// The `driver_data` of the row `key` matches, `None` when Linux would not bind.
#[must_use]
pub fn quirks_for(key: PciKey) -> Option<Quirks> {
    row_for(key).map(|r| r.quirks)
}

/// `tg3_10_100_only_device()` given the table flags, the ASIC, whether
/// the PHY is a FET, and whether a 5703's `GRC_MISC_CFG` board id is one
/// of the two 10/100 boards (`0x8000`, `0x4000`; [`board_5703_10_100`]).
#[must_use]
pub const fn ten_100_only(quirks: Quirks, is_5705: bool, fet: bool, board_5703: bool) -> bool {
    if fet || board_5703 {
        return true;
    }
    if quirks.contains(Quirks::TEN_100_ONLY) {
        if is_5705 {
            return quirks.contains(Quirks::F5705_10_100);
        }
        return true;
    }
    false
}

/// The 5703 boards `tg3_10_100_only_device()` knows to be 10/100 by their
/// `GRC_MISC_CFG_BOARD_ID_MASK` value.
#[must_use]
pub const fn board_5703_10_100(board_id: u32) -> bool {
    board_id == 0x8000 || board_id == 0x4000
}

/// `subsys_id_to_phy_id`: the PHY of boards with no PHY id in NIC SRAM,
/// by subsystem (`0` is a SerDes board).
pub const SUBSYS_PHY_IDS: &[(u16, u16, u32)] = &[
    (vendor::BROADCOM, 0x1644, crate::phy::id::BCM5401),
    (vendor::BROADCOM, 0x0001, crate::phy::id::BCM5701),
    (vendor::BROADCOM, 0x0002, crate::phy::id::BCM8002),
    (vendor::BROADCOM, 0x0003, 0),
    (vendor::BROADCOM, 0x0005, crate::phy::id::BCM5701),
    (vendor::BROADCOM, 0x0006, crate::phy::id::BCM5701),
    (vendor::BROADCOM, 0x0007, 0),
    (vendor::BROADCOM, 0x0008, crate::phy::id::BCM5701),
    (vendor::BROADCOM, 0x8008, crate::phy::id::BCM5701),
    (vendor::BROADCOM, 0x0009, crate::phy::id::BCM5703),
    (vendor::BROADCOM, 0x8009, crate::phy::id::BCM5703),
    (vendor_ids::COM3, 0x1000, crate::phy::id::BCM5401),
    (vendor_ids::COM3, 0x1006, crate::phy::id::BCM5701),
    (vendor_ids::COM3, 0x1004, 0),
    (vendor_ids::COM3, 0x1007, crate::phy::id::BCM5701),
    (vendor_ids::COM3, 0x1008, crate::phy::id::BCM5701),
    (vendor::DELL, 0x00d1, crate::phy::id::BCM5401),
    (vendor::DELL, 0x0106, crate::phy::id::BCM5401),
    (vendor::DELL, 0x0109, crate::phy::id::BCM5411),
    (vendor::DELL, 0x010a, crate::phy::id::BCM5411),
    (vendor_ids::COMPAQ, 0x007c, crate::phy::id::BCM5701),
    (vendor_ids::COMPAQ, 0x009a, crate::phy::id::BCM5701),
    (vendor_ids::COMPAQ, 0x007d, 0),
    (vendor_ids::COMPAQ, 0x0085, crate::phy::id::BCM5701),
    (vendor_ids::COMPAQ, 0x0099, crate::phy::id::BCM5701),
    (vendor::IBM, 0x0281, 0),
];

/// `tg3_lookup_by_subsys()`.
#[must_use]
pub fn phy_id_by_subsys(subsystem: PciId) -> Option<u32> {
    SUBSYS_PHY_IDS
        .iter()
        .find(|&&(v, d, _)| v == subsystem.vendor && d == subsystem.device)
        .map(|&(_, _, id)| id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_binds_what_linux_binds() {
        let k = |d| PciKey::new(PciId::new(vendor::BROADCOM, d));
        assert_eq!(quirks_for(k(dev::TIGON3_5720)), Some(Quirks::NONE));
        assert_eq!(quirks_for(k(dev::TIGON3_5751F)), Some(TEN_100));
        assert_eq!(quirks_for(k(dev::TIGON3_5705F)), Some(TEN_100_5705));
        assert_eq!(quirks_for(k(0x1234)), None);
        // The Lenovo 5787M is 10/100; any other 5787M is not.
        let lenovo = k(dev::TIGON3_5787M).with_subsystem(PciId::new(vendor::LENOVO, 0x3056));
        assert_eq!(quirks_for(lenovo), Some(TEN_100));
        let other = k(dev::TIGON3_5787M).with_subsystem(PciId::new(vendor::LENOVO, 0x1));
        assert_eq!(quirks_for(other), Some(Quirks::NONE));
        assert_eq!(
            quirks_for(PciKey::new(PciId::new(
                vendor_ids::ALTIMA,
                dev::ALTIMA_AC1000
            ))),
            Some(Quirks::NONE)
        );
    }

    #[test]
    fn ten_100_rules() {
        assert!(ten_100_only(Quirks::NONE, false, true, false));
        assert!(ten_100_only(TEN_100, false, false, false));
        assert!(!ten_100_only(TEN_100, true, false, false));
        assert!(ten_100_only(TEN_100_5705, true, false, false));
        assert!(!ten_100_only(Quirks::NONE, true, false, false));
        assert!(ten_100_only(
            Quirks::NONE,
            false,
            false,
            board_5703_10_100(0x8000)
        ));
        assert!(!board_5703_10_100(0x2000));
    }

    #[test]
    fn subsys_phys() {
        assert_eq!(
            phy_id_by_subsys(PciId::new(vendor::DELL, 0x0109)),
            Some(crate::phy::id::BCM5411)
        );
        assert_eq!(phy_id_by_subsys(PciId::new(vendor::IBM, 0x0281)), Some(0));
        assert_eq!(phy_id_by_subsys(PciId::new(vendor::IBM, 0x1)), None);
    }
}
