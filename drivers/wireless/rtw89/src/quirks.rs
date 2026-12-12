//! Which PCI functions the driver binds and what it knows about them
//! (Linux `rtw8852ae.c` `rtw89_8852ae_id_table`, `rtw8852be.c`,
//! `rtw8851be.c`, `rtw8852ce.c`, `rtw8922ae.c`; the subsystem-keyed
//! `rtw89_pci_ssid_quirk` tables), resolved once at attach.
//!
//! The DMI-keyed quirks (`rtw8852c_pci_quirks`, `RTW89_QUIRK_PCI_BER` on
//! two Dell laptops) cannot be keyed on a [`PciKey`]; a caller that knows
//! the platform sets them in [`Config::quirks`](crate::ctrl::Config::quirks).

use hw::pci::{PciId, PciKey, vendor};

use crate::chip::{self, ChipInfo};

hw::flags! {
    /// `enum rtw89_quirks`, as a set.
    pub struct Quirks(u32) {
        /// `RTW89_QUIRK_PCI_BER`: PCIe PHY BER tuning (`rtw89_pci_ber()`).
        PCI_BER = 0, "RTW89_QUIRK_PCI_BER";
        /// `RTW89_QUIRK_THERMAL_PROT_120C`.
        THERMAL_PROT_120C = 1, "RTW89_QUIRK_THERMAL_PROT_120C";
        /// `RTW89_QUIRK_THERMAL_PROT_110C`.
        THERMAL_PROT_110C = 2, "RTW89_QUIRK_THERMAL_PROT_110C";
        /// `RTW89_QUIRK_DISABLE_2GHZ`.
        DISABLE_2GHZ = 5, "RTW89_QUIRK_DISABLE_2GHZ";
        /// `RTW89_QUIRK_1ANT`.
        ONE_ANT = 6, "RTW89_QUIRK_1ANT";
    }
}

/// The id tables, as one: device id → chip row.
pub const IDS: &[(u16, &ChipInfo)] = &[
    (0x8852, &chip::RTL8852A),
    (0xa85a, &chip::RTL8852A),
    (0xb852, &chip::RTL8852B),
    (0xb85b, &chip::RTL8852B),
    (0xb851, &chip::RTL8851B),
    (0xc852, &chip::RTL8852C),
    (0x8922, &chip::RTL8922A),
    // linux: rtw89_8922ae_vs_info (a variant with a newer minimum firmware)
    (0x892b, &chip::RTL8922A),
];

/// `rtw8922a_pci_ssid_quirks`: (device, subsystem) → quirks.
pub const SSID_QUIRKS: &[(u16, PciId, Quirks)] = &[(
    0x8922,
    PciId::new(0x10ec, 0xa891),
    Quirks::THERMAL_PROT_120C,
)];

/// The chip row Linux would bind to this function, `None` if none would.
#[must_use]
pub fn board_for(key: PciKey) -> Option<&'static ChipInfo> {
    if key.id.vendor != vendor::REALTEK {
        return None;
    }
    IDS.iter()
        .find(|(d, _)| *d == key.id.device)
        .map(|(_, c)| *c)
}

/// `rtw89_check_pci_ssid_quirks()`: the subsystem-keyed quirks.
#[must_use]
pub fn quirks_for(key: PciKey) -> Quirks {
    SSID_QUIRKS
        .iter()
        .filter(|(d, ss, _)| *d == key.id.device && *ss == key.subsystem)
        .fold(Quirks::NONE, |a, (_, _, q)| Quirks(a.0 | q.0))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::ChipId;

    #[test]
    fn binds_linux_ids() {
        let k = |d| PciKey::new(PciId::new(vendor::REALTEK, d));
        assert_eq!(board_for(k(0xb852)).map(|c| c.id), Some(ChipId::Rtl8852B));
        assert_eq!(board_for(k(0x892b)).map(|c| c.id), Some(ChipId::Rtl8922A));
        assert!(board_for(k(0x8168)).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x8086, 0x8852))).is_none());
        let dell = k(0x8922).with_subsystem(PciId::new(0x10ec, 0xa891));
        assert_eq!(quirks_for(dell), Quirks::THERMAL_PROT_120C);
        assert_eq!(quirks_for(k(0x8922)), Quirks::NONE);
    }
}
