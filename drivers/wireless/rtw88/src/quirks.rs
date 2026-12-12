//! Which PCI functions the driver binds and what it knows about them
//! (Linux `rtw8822be.c` `rtw_8822be_id_table`, `rtw8822ce.c`,
//! `rtw8821ce.c`, `rtw8723de.c`, `rtw8814ae.c`; `pci.c` `rtw_pci_quirks[]`
//! and the module parameters it sets), resolved once at attach.
//!
//! Linux's platform quirks are keyed on DMI strings, which a function's
//! [`PciKey`] does not carry: [`dmi_quirks`] takes the strings the caller
//! read from its firmware tables, and the result goes in
//! [`Config::quirks`](crate::ctrl::Config::quirks) before attach.

use hw::pci::{PciKey, vendor};

use crate::chip::{self, ChipInfo};

hw::flags! {
    /// `enum rtw88_quirk_dis_caps`, and the module parameters Linux uses for the same.
    pub struct Quirks(u32) {
        /// `QUIRK_DIS_CAP_PCI_ASPM` / `disable_aspm`: never enable CLKREQ or ASPM L1.
        NO_ASPM = 0, "QUIRK_DIS_CAP_PCI_ASPM";
        /// `QUIRK_DIS_CAP_LPS_DEEP` / `rtw_disable_lps_deep_mode`.
        NO_LPS_DEEP = 1, "QUIRK_DIS_CAP_LPS_DEEP";
        /// `rtwpci->rx_no_aspm`: leave ASPM L1 while polling RX (RTL8821CE
        /// behind an Intel bridge; see [`rx_no_aspm`]).
        RX_NO_ASPM = 2, "rx_no_aspm";
    }
}

/// The id tables, as one: device id → chip row.
pub const IDS: &[(u16, &ChipInfo)] = &[
    (0xb822, &chip::RTL8822B),
    (0xc822, &chip::RTL8822C),
    (0xc82f, &chip::RTL8822C),
    (0xb821, &chip::RTL8821C),
    (0xc821, &chip::RTL8821C),
    (0xd723, &chip::RTL8723D),
    (0x8813, &chip::RTL8814A),
];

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

/// The id-keyed quirks: none in Linux (rtw88 has no subsystem table).
#[must_use]
pub const fn quirks_for(_key: PciKey) -> Quirks {
    Quirks::NONE
}

/// `rtw_pci_probe()`: RTL8821CE behind an Intel upstream bridge polls RX
/// with ASPM L1 off. `bridge_vendor` is the upstream bridge's vendor id.
#[must_use]
pub fn rx_no_aspm(chip: &ChipInfo, bridge_vendor: Option<u16>) -> Quirks {
    if chip.rx_no_aspm_intel_bridge && bridge_vendor == Some(vendor::INTEL) {
        Quirks::RX_NO_ASPM
    } else {
        Quirks::NONE
    }
}

/// One `rtw_pci_quirks[]` row: every non-empty field must equal the
/// platform's DMI string of that name.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DmiRow {
    /// `.ident`.
    pub ident: &'static str,
    /// `DMI_SYS_VENDOR`.
    pub sys_vendor: &'static str,
    /// `DMI_PRODUCT_NAME`.
    pub product_name: &'static str,
    /// `DMI_PRODUCT_SKU`.
    pub product_sku: &'static str,
    /// `DMI_BOARD_NAME`.
    pub board_name: &'static str,
    /// What it disables.
    pub quirks: Quirks,
}

const BOTH: Quirks = Quirks(Quirks::NO_ASPM.0 | Quirks::NO_LPS_DEEP.0);

/// `rtw_pci_quirks[]`.
pub const DMI_QUIRKS: &[DmiRow] = &[
    DmiRow {
        ident: "HP Notebook - P3S95EA#ACB",
        sys_vendor: "HP",
        product_name: "HP Notebook",
        product_sku: "P3S95EA#ACB",
        board_name: "",
        quirks: BOTH,
    },
    DmiRow {
        ident: "ASUS TUF Gaming A15 FA506II",
        sys_vendor: "ASUSTeK COMPUTER INC.",
        product_name: "",
        product_sku: "",
        board_name: "FA506II",
        quirks: BOTH,
    },
    DmiRow {
        ident: "ASUS TUF Gaming A15 FA506IH",
        sys_vendor: "ASUSTeK COMPUTER INC.",
        product_name: "",
        product_sku: "",
        board_name: "FA506IH",
        quirks: BOTH,
    },
    DmiRow {
        ident: "Dell Vostro 15 3530",
        sys_vendor: "Dell Inc.",
        product_name: "Vostro 15 3530",
        product_sku: "",
        board_name: "",
        quirks: BOTH,
    },
    DmiRow {
        ident: "Lenovo IdeaPad S340-14IWL",
        sys_vendor: "LENOVO",
        product_name: "81N4",
        product_sku: "",
        board_name: "",
        quirks: Quirks::NO_ASPM,
    },
];

/// The platform's DMI strings (empty where unknown).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Dmi<'a> {
    /// `DMI_SYS_VENDOR`.
    pub sys_vendor: &'a str,
    /// `DMI_PRODUCT_NAME`.
    pub product_name: &'a str,
    /// `DMI_PRODUCT_SKU`.
    pub product_sku: &'a str,
    /// `DMI_BOARD_NAME`.
    pub board_name: &'a str,
}

/// `dmi_check_system(rtw_pci_quirks)`. `DMI_MATCH` is a substring match.
#[must_use]
pub fn dmi_quirks(d: &Dmi<'_>) -> Quirks {
    let m = |want: &str, have: &str| want.is_empty() || have.contains(want);
    DMI_QUIRKS
        .iter()
        .filter(|r| {
            m(r.sys_vendor, d.sys_vendor)
                && m(r.product_name, d.product_name)
                && m(r.product_sku, d.product_sku)
                && m(r.board_name, d.board_name)
        })
        .fold(Quirks::NONE, |a, r| a | r.quirks)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::chip::ChipId;
    use hw::PciId;

    #[test]
    fn binds_linux_ids() {
        let k = |d| PciKey::new(PciId::new(vendor::REALTEK, d));
        assert_eq!(board_for(k(0xb822)).map(|c| c.id), Some(ChipId::Rtl8822B));
        assert_eq!(board_for(k(0xc82f)).map(|c| c.id), Some(ChipId::Rtl8822C));
        assert_eq!(board_for(k(0xd723)).map(|c| c.id), Some(ChipId::Rtl8723D));
        assert_eq!(board_for(k(0x8813)).map(|c| c.id), Some(ChipId::Rtl8814A));
        assert!(board_for(k(0x8852)).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x8086, 0xb822))).is_none());
        assert_eq!(quirks_for(k(0xb822)), Quirks::NONE);
        assert_eq!(
            rx_no_aspm(&chip::RTL8821C, Some(vendor::INTEL)),
            Quirks::RX_NO_ASPM
        );
        assert_eq!(
            rx_no_aspm(&chip::RTL8822B, Some(vendor::INTEL)),
            Quirks::NONE
        );
    }

    #[test]
    fn dmi_rows() {
        let d = Dmi {
            sys_vendor: "LENOVO",
            product_name: "81N4",
            ..Dmi::default()
        };
        assert_eq!(dmi_quirks(&d), Quirks::NO_ASPM);
        let d = Dmi {
            sys_vendor: "ASUSTeK COMPUTER INC.",
            board_name: "FA506IH",
            ..Dmi::default()
        };
        assert_eq!(dmi_quirks(&d), BOTH);
        assert_eq!(dmi_quirks(&Dmi::default()), Quirks::NONE);
    }
}
