//! Linux's i801 table as data: the `FEATURE_*` bits (`i801_priv.features`),
//! the `i801_ids[]` PCI table with each chip's feature set, and the
//! probe-time adjustments `i801_probe` makes to it (`disable_features`,
//! the block-process-call dependency, the interrupt rules).

use pure_hw::{PciId, flags};

/// `PCI_VENDOR_ID_INTEL`.
pub const PCI_VENDOR_ID_INTEL: u16 = 0x8086;

flags! {
    /// `FEATURE_*`, bit-compatible with `i801_priv.features` and with the
    /// `disable_features` module parameter.
    pub struct Features(u32) {
        /// Hardware SMBus PEC (`SMBAUXCTL_CRC`).
        SMBUS_PEC = 0, "FEATURE_SMBUS_PEC";
        /// The 32-byte block buffer (`SMBAUXCTL_E32B`).
        BLOCK_BUFFER = 1, "FEATURE_BLOCK_BUFFER";
        /// SMBus 2.0 Block Process Call (needs the block buffer).
        BLOCK_PROC = 2, "FEATURE_BLOCK_PROC";
        /// I2C block read (`I801_I2C_BLOCK_DATA`).
        I2C_BLOCK_READ = 3, "FEATURE_I2C_BLOCK_READ";
        /// Completion by interrupt.
        IRQ = 4, "FEATURE_IRQ";
        /// SMBus Host Notify (needs an interrupt in Linux).
        HOST_NOTIFY = 5, "FEATURE_HOST_NOTIFY";
        /// An Integrated Device Function controller (Patsburg, Wellsburg).
        IDF = 15, "FEATURE_IDF";
        /// TCO watchdog in the Sunrise Point style (the watchdog is the caller's).
        TCO_SPT = 16, "FEATURE_TCO_SPT";
        /// TCO watchdog in the Cannon Lake style (the watchdog is the caller's).
        TCO_CNL = 17, "FEATURE_TCO_CNL";
    }
}

/// `FEATURES_ICH4`.
pub const FEATURES_ICH4: Features =
    Features(Features::SMBUS_PEC.0 | Features::BLOCK_BUFFER.0 | Features::HOST_NOTIFY.0);
/// `FEATURES_ICH5`.
pub const FEATURES_ICH5: Features = Features(
    FEATURES_ICH4.0 | Features::BLOCK_PROC.0 | Features::I2C_BLOCK_READ.0 | Features::IRQ.0,
);

/// The bits `disable_features` may clear (the first six; IDF and TCO are
/// not features a user turns off).
pub const DISABLEABLE: Features = Features(0x3f);

/// One row of `i801_ids[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct I801 {
    /// Vendor and device.
    pub id: PciId,
    /// Linux's `PCI_DEVICE_ID_INTEL_*` suffix.
    pub name: &'static str,
    /// `driver_data`.
    pub features: Features,
}

/// `i801_ids[]`, in Linux's order.
pub const I801_IDS: &[I801] = &[
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2413),
        name: "82801AA_3",
        features: Features::NONE,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2423),
        name: "82801AB_3",
        features: Features::NONE,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2443),
        name: "82801BA_2",
        features: Features::NONE,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2483),
        name: "82801CA_3",
        features: Features::HOST_NOTIFY,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x24c3),
        name: "82801DB_3",
        features: FEATURES_ICH4,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x24d3),
        name: "82801EB_3",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x25a4),
        name: "ESB_4",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x266a),
        name: "ICH6_16",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x27da),
        name: "ICH7_17",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x269b),
        name: "ESB2_17",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x283e),
        name: "ICH8_5",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2930),
        name: "ICH9_6",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x5032),
        name: "EP80579_1",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x3a30),
        name: "ICH10_4",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x3a60),
        name: "ICH10_5",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x3b30),
        name: "5_3400_SERIES_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1c22),
        name: "COUGARPOINT_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1d22),
        name: "PATSBURG_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1d70),
        name: "PATSBURG_SMBUS_IDF0",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1d71),
        name: "PATSBURG_SMBUS_IDF1",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1d72),
        name: "PATSBURG_SMBUS_IDF2",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2330),
        name: "DH89XXCC_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1e22),
        name: "PANTHERPOINT_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8c22),
        name: "LYNXPOINT_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x9c22),
        name: "LYNXPOINT_LP_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1f3c),
        name: "AVOTON_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8d22),
        name: "WELLSBURG_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8d7d),
        name: "WELLSBURG_SMBUS_MS0",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8d7e),
        name: "WELLSBURG_SMBUS_MS1",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8d7f),
        name: "WELLSBURG_SMBUS_MS2",
        features: FEATURES_ICH5.with(Features::IDF),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x23b0),
        name: "COLETOCREEK_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x31d4),
        name: "GEMINILAKE_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x8ca2),
        name: "WILDCATPOINT_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x9ca2),
        name: "WILDCATPOINT_LP_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x0f12),
        name: "BAYTRAIL_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x2292),
        name: "BRASWELL_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa123),
        name: "SUNRISEPOINT_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x9d23),
        name: "SUNRISEPOINT_LP_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x18df),
        name: "CDF_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x19df),
        name: "DNV_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x1bc9),
        name: "EBG_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x5ad4),
        name: "BROXTON_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa1a3),
        name: "LEWISBURG_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa223),
        name: "LEWISBURG_SSKU_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa2a3),
        name: "KABYLAKE_PCH_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa323),
        name: "CANNONLAKE_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x9da3),
        name: "CANNONLAKE_LP_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x34a3),
        name: "ICELAKE_LP_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x38a3),
        name: "ICELAKE_N_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x02a3),
        name: "COMETLAKE_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x06a3),
        name: "COMETLAKE_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa3a3),
        name: "COMETLAKE_V_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_SPT),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x4b23),
        name: "ELKHART_LAKE_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xa0a3),
        name: "TIGERLAKE_LP_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x43a3),
        name: "TIGERLAKE_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x4da3),
        name: "JASPER_LAKE_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x7aa3),
        name: "ALDER_LAKE_S_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x51a3),
        name: "ALDER_LAKE_P_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x54a3),
        name: "ALDER_LAKE_M_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x7a23),
        name: "RAPTOR_LAKE_S_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x7e22),
        name: "METEOR_LAKE_P_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xae22),
        name: "METEOR_LAKE_SOC_S_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x7f23),
        name: "METEOR_LAKE_PCH_S_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x5796),
        name: "BIRCH_STREAM_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x5827),
        name: "DIAMOND_RAPIDS_SMBUS",
        features: FEATURES_ICH5,
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x7722),
        name: "ARROW_LAKE_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xe322),
        name: "PANTHER_LAKE_H_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0xe422),
        name: "PANTHER_LAKE_P_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x4d22),
        name: "WILDCAT_LAKE_U_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
    I801 {
        id: PciId::new(PCI_VENDOR_ID_INTEL, 0x6e23),
        name: "NOVA_LAKE_S_SMBUS",
        features: FEATURES_ICH5.with(Features::TCO_CNL),
    },
];

/// The `i801_ids[]` row for `id`, if `i2c-i801` binds it.
#[must_use]
pub fn board_for(id: PciId) -> Option<&'static I801> {
    I801_IDS.iter().find(|r| r.id == id)
}

/// The table's feature set for `id` (`id->driver_data`).
#[must_use]
pub fn pci_quirks(id: PciId) -> Option<Features> {
    board_for(id).map(|r| r.features)
}

/// What `i801_probe` leaves of the table's features before touching the
/// hardware: the user's `disable_features` (only the first six bits),
/// then "the block process call uses block buffer mode".
#[must_use]
pub const fn apply_disable(table: Features, disable: Features) -> Features {
    let mut f = table.without(Features(disable.0 & DISABLEABLE.0));
    if !f.contains(Features::BLOCK_BUFFER) {
        f = f.without(Features::BLOCK_PROC);
    }
    f
}

/// What `i801_probe` leaves after reading the hardware: no interrupt if
/// `SMBHSTCFG_SMB_SMI_EN` routes completion to SMI#, or if no interrupt
/// line is connected (`IRQ_NOTCONNECTED`); and "host notification uses an
/// interrupt", so no Host Notify without one.
#[must_use]
pub const fn apply_probe(features: Features, smi: bool, irq_connected: bool) -> Features {
    let mut f = features;
    if smi || !irq_connected {
        f = f.without(Features::IRQ);
    }
    if !f.contains(Features::IRQ) {
        f = f.without(Features::HOST_NOTIFY);
    }
    f
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_rows() {
        assert_eq!(I801_IDS.len(), 70);
        let ich9 = board_for(PciId::new(PCI_VENDOR_ID_INTEL, 0x2930)).unwrap();
        assert_eq!(ich9.name, "ICH9_6");
        assert_eq!(ich9.features, FEATURES_ICH5);
        assert_eq!(FEATURES_ICH5.0, 0x3f);
        assert_eq!(
            pci_quirks(PciId::new(PCI_VENDOR_ID_INTEL, 0x2483)),
            Some(Features::HOST_NOTIFY)
        );
        assert_eq!(
            pci_quirks(PciId::new(PCI_VENDOR_ID_INTEL, 0x2413)),
            Some(Features::NONE)
        );
        assert!(
            pci_quirks(PciId::new(PCI_VENDOR_ID_INTEL, 0xa323))
                .unwrap()
                .contains(Features::TCO_CNL)
        );
        assert!(pci_quirks(PciId::new(0x1022, 0x790b)).is_none());
        // Ids are unique.
        for (i, a) in I801_IDS.iter().enumerate() {
            assert!(I801_IDS[i + 1..].iter().all(|b| b.id != a.id), "{}", a.name);
        }
    }

    #[test]
    fn probe_rules() {
        let f = apply_disable(FEATURES_ICH5, Features::BLOCK_BUFFER);
        assert!(!f.contains(Features::BLOCK_PROC));
        assert_eq!(apply_disable(FEATURES_ICH5, Features::IDF), FEATURES_ICH5);
        let p = apply_probe(FEATURES_ICH5, false, false);
        assert!(!p.contains(Features::IRQ) && !p.contains(Features::HOST_NOTIFY));
        let p = apply_probe(FEATURES_ICH5, true, true);
        assert!(!p.contains(Features::IRQ));
        assert_eq!(apply_probe(FEATURES_ICH5, false, true), FEATURES_ICH5);
    }
}
