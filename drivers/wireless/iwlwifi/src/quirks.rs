//! Linux's PCI id table as data (`pcie/drv.c` `iwl_hw_card_ids[]`, the
//! 7000-and-later rows) and the lookup `iwl_pci_probe()` makes with it.
//!
//! An entry matches on the device id and, where Linux names one, the
//! subsystem device id (the vendor is always Intel, the subsystem vendor
//! always `PCI_ANY_ID`). The first matching row wins, as in the PCI core.
//! The second-stage table Linux consults after reading `CSR_HW_REV` and
//! `CSR_HW_RF_ID` (`iwl_dev_info_table`: RF configuration, firmware file
//! name, marketing name) is not here: it names firmware files and radio
//! capabilities, which are the op mode's.

use hw::pci::{PciKey, vendor};

use crate::family::{
    MAC_7000, MAC_8000, MAC_9000, MAC_9560, MAC_9560_LONG_LATENCY, MAC_9560_SHARED_CLK, MAC_AX200,
    MAC_BZ, MAC_GL, MAC_MA, MAC_QU, MAC_QU_LONG_LATENCY, MAC_QU_MEDIUM_LATENCY, MAC_SC, MAC_SO,
    MAC_SO_LONG_LATENCY, MAC_SO_LONG_LATENCY_IMR, MAC_TY, MacCfg,
};

/// One row of `iwl_hw_card_ids[]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciEntry {
    /// The device id.
    pub device: u16,
    /// The subsystem device id, or `None` for `PCI_ANY_ID`.
    pub subdevice: Option<u16>,
    /// The `struct iwl_mac_cfg` the row resolves to.
    pub mac: &'static MacCfg,
}

impl PciEntry {
    /// Does this row match `device:subdevice`?
    #[must_use]
    pub const fn matches(&self, device: u16, subdevice: u16) -> bool {
        self.device == device
            && match self.subdevice {
                None => true,
                Some(s) => s == subdevice,
            }
    }
}

const fn e(device: u16, subdevice: Option<u16>, mac: &'static MacCfg) -> PciEntry {
    PciEntry {
        device,
        subdevice,
        mac,
    }
}

/// `iwl_hw_card_ids[]`, 7000 family and later, in Linux's order.
pub static PCI_TABLE: &[PciEntry] = &[
    e(0x08B1, Some(0x4070), &MAC_7000),
    e(0x08B1, Some(0x4072), &MAC_7000),
    e(0x08B1, Some(0x4170), &MAC_7000),
    e(0x08B1, Some(0x4C60), &MAC_7000),
    e(0x08B1, Some(0x4C70), &MAC_7000),
    e(0x08B1, Some(0x4060), &MAC_7000),
    e(0x08B1, Some(0x406A), &MAC_7000),
    e(0x08B1, Some(0x4160), &MAC_7000),
    e(0x08B1, Some(0x4062), &MAC_7000),
    e(0x08B1, Some(0x4162), &MAC_7000),
    e(0x08B2, Some(0x4270), &MAC_7000),
    e(0x08B2, Some(0x4272), &MAC_7000),
    e(0x08B2, Some(0x4260), &MAC_7000),
    e(0x08B2, Some(0x426A), &MAC_7000),
    e(0x08B2, Some(0x4262), &MAC_7000),
    e(0x08B1, Some(0x4470), &MAC_7000),
    e(0x08B1, Some(0x4472), &MAC_7000),
    e(0x08B1, Some(0x4460), &MAC_7000),
    e(0x08B1, Some(0x446A), &MAC_7000),
    e(0x08B1, Some(0x4462), &MAC_7000),
    e(0x08B1, Some(0x4870), &MAC_7000),
    e(0x08B1, Some(0x486E), &MAC_7000),
    e(0x08B1, Some(0x4A70), &MAC_7000),
    e(0x08B1, Some(0x4A6E), &MAC_7000),
    e(0x08B1, Some(0x4A6C), &MAC_7000),
    e(0x08B1, Some(0x4570), &MAC_7000),
    e(0x08B1, Some(0x4560), &MAC_7000),
    e(0x08B2, Some(0x4370), &MAC_7000),
    e(0x08B2, Some(0x4360), &MAC_7000),
    e(0x08B1, Some(0x5070), &MAC_7000),
    e(0x08B1, Some(0x5072), &MAC_7000),
    e(0x08B1, Some(0x5170), &MAC_7000),
    e(0x08B1, Some(0x5770), &MAC_7000),
    e(0x08B1, Some(0x4020), &MAC_7000),
    e(0x08B1, Some(0x402A), &MAC_7000),
    e(0x08B2, Some(0x4220), &MAC_7000),
    e(0x08B1, Some(0x4420), &MAC_7000),
    e(0x08B1, Some(0xC070), &MAC_7000),
    e(0x08B1, Some(0xC072), &MAC_7000),
    e(0x08B1, Some(0xC170), &MAC_7000),
    e(0x08B1, Some(0xC060), &MAC_7000),
    e(0x08B1, Some(0xC06A), &MAC_7000),
    e(0x08B1, Some(0xC160), &MAC_7000),
    e(0x08B1, Some(0xC062), &MAC_7000),
    e(0x08B1, Some(0xC162), &MAC_7000),
    e(0x08B1, Some(0xC770), &MAC_7000),
    e(0x08B1, Some(0xC760), &MAC_7000),
    e(0x08B2, Some(0xC270), &MAC_7000),
    e(0x08B1, Some(0xCC70), &MAC_7000),
    e(0x08B1, Some(0xCC60), &MAC_7000),
    e(0x08B2, Some(0xC272), &MAC_7000),
    e(0x08B2, Some(0xC260), &MAC_7000),
    e(0x08B2, Some(0xC26A), &MAC_7000),
    e(0x08B2, Some(0xC262), &MAC_7000),
    e(0x08B1, Some(0xC470), &MAC_7000),
    e(0x08B1, Some(0xC472), &MAC_7000),
    e(0x08B1, Some(0xC460), &MAC_7000),
    e(0x08B1, Some(0xC462), &MAC_7000),
    e(0x08B1, Some(0xC570), &MAC_7000),
    e(0x08B1, Some(0xC560), &MAC_7000),
    e(0x08B2, Some(0xC370), &MAC_7000),
    e(0x08B1, Some(0xC360), &MAC_7000),
    e(0x08B1, Some(0xC020), &MAC_7000),
    e(0x08B1, Some(0xC02A), &MAC_7000),
    e(0x08B2, Some(0xC220), &MAC_7000),
    e(0x08B1, Some(0xC420), &MAC_7000),
    e(0x08B3, Some(0x0070), &MAC_7000),
    e(0x08B3, Some(0x0072), &MAC_7000),
    e(0x08B3, Some(0x0170), &MAC_7000),
    e(0x08B3, Some(0x0172), &MAC_7000),
    e(0x08B3, Some(0x0060), &MAC_7000),
    e(0x08B3, Some(0x0062), &MAC_7000),
    e(0x08B4, Some(0x0270), &MAC_7000),
    e(0x08B4, Some(0x0272), &MAC_7000),
    e(0x08B3, Some(0x0470), &MAC_7000),
    e(0x08B3, Some(0x0472), &MAC_7000),
    e(0x08B4, Some(0x0370), &MAC_7000),
    e(0x08B3, Some(0x8070), &MAC_7000),
    e(0x08B3, Some(0x8072), &MAC_7000),
    e(0x08B3, Some(0x8170), &MAC_7000),
    e(0x08B3, Some(0x8172), &MAC_7000),
    e(0x08B3, Some(0x8060), &MAC_7000),
    e(0x08B3, Some(0x8062), &MAC_7000),
    e(0x08B4, Some(0x8270), &MAC_7000),
    e(0x08B4, Some(0x8370), &MAC_7000),
    e(0x08B4, Some(0x8272), &MAC_7000),
    e(0x08B3, Some(0x8470), &MAC_7000),
    e(0x08B3, Some(0x8570), &MAC_7000),
    e(0x08B3, Some(0x1070), &MAC_7000),
    e(0x08B3, Some(0x1170), &MAC_7000),
    e(0x3165, Some(0x4010), &MAC_7000),
    e(0x3165, Some(0x4012), &MAC_7000),
    e(0x3166, Some(0x4212), &MAC_7000),
    e(0x3165, Some(0x4410), &MAC_7000),
    e(0x3165, Some(0x4510), &MAC_7000),
    e(0x3165, Some(0x4110), &MAC_7000),
    e(0x3166, Some(0x4310), &MAC_7000),
    e(0x3166, Some(0x4210), &MAC_7000),
    e(0x3165, Some(0x8010), &MAC_7000),
    e(0x3165, Some(0x8110), &MAC_7000),
    e(0x24FB, Some(0x2010), &MAC_7000),
    e(0x24FB, Some(0x2110), &MAC_7000),
    e(0x24FB, Some(0x2050), &MAC_7000),
    e(0x24FB, Some(0x2150), &MAC_7000),
    e(0x24FB, Some(0x0000), &MAC_7000),
    e(0x095A, Some(0x5010), &MAC_7000),
    e(0x095A, Some(0x5110), &MAC_7000),
    e(0x095A, Some(0x5100), &MAC_7000),
    e(0x095B, Some(0x5310), &MAC_7000),
    e(0x095B, Some(0x5302), &MAC_7000),
    e(0x095B, Some(0x5210), &MAC_7000),
    e(0x095A, Some(0x5C10), &MAC_7000),
    e(0x095A, Some(0x5012), &MAC_7000),
    e(0x095A, Some(0x5412), &MAC_7000),
    e(0x095A, Some(0x5410), &MAC_7000),
    e(0x095A, Some(0x5510), &MAC_7000),
    e(0x095A, Some(0x5400), &MAC_7000),
    e(0x095A, Some(0x1010), &MAC_7000),
    e(0x095A, Some(0x5000), &MAC_7000),
    e(0x095A, Some(0x500A), &MAC_7000),
    e(0x095B, Some(0x5200), &MAC_7000),
    e(0x095A, Some(0x5002), &MAC_7000),
    e(0x095A, Some(0x5102), &MAC_7000),
    e(0x095B, Some(0x5202), &MAC_7000),
    e(0x095A, Some(0x9010), &MAC_7000),
    e(0x095A, Some(0x9012), &MAC_7000),
    e(0x095A, Some(0x900A), &MAC_7000),
    e(0x095A, Some(0x9110), &MAC_7000),
    e(0x095A, Some(0x9112), &MAC_7000),
    e(0x095B, Some(0x9210), &MAC_7000),
    e(0x095B, Some(0x9200), &MAC_7000),
    e(0x095A, Some(0x9510), &MAC_7000),
    e(0x095B, Some(0x9310), &MAC_7000),
    e(0x095A, Some(0x9410), &MAC_7000),
    e(0x095A, Some(0x5020), &MAC_7000),
    e(0x095A, Some(0x502A), &MAC_7000),
    e(0x095A, Some(0x5420), &MAC_7000),
    e(0x095A, Some(0x5090), &MAC_7000),
    e(0x095A, Some(0x5190), &MAC_7000),
    e(0x095A, Some(0x5590), &MAC_7000),
    e(0x095B, Some(0x5290), &MAC_7000),
    e(0x095A, Some(0x5490), &MAC_7000),
    e(0x095A, Some(0x5F10), &MAC_7000),
    e(0x095B, Some(0x5212), &MAC_7000),
    e(0x095B, Some(0x520A), &MAC_7000),
    e(0x095A, Some(0x9000), &MAC_7000),
    e(0x095A, Some(0x9400), &MAC_7000),
    e(0x095A, Some(0x9E10), &MAC_7000),
    e(0x24F3, Some(0x0010), &MAC_8000),
    e(0x24F3, Some(0x1010), &MAC_8000),
    e(0x24F3, Some(0x10B0), &MAC_8000),
    e(0x24F3, Some(0x0130), &MAC_8000),
    e(0x24F3, Some(0x1130), &MAC_8000),
    e(0x24F3, Some(0x0132), &MAC_8000),
    e(0x24F3, Some(0x1132), &MAC_8000),
    e(0x24F3, Some(0x0110), &MAC_8000),
    e(0x24F3, Some(0x01F0), &MAC_8000),
    e(0x24F3, Some(0x0012), &MAC_8000),
    e(0x24F3, Some(0x1012), &MAC_8000),
    e(0x24F3, Some(0x1110), &MAC_8000),
    e(0x24F3, Some(0x0050), &MAC_8000),
    e(0x24F3, Some(0x0250), &MAC_8000),
    e(0x24F3, Some(0x1050), &MAC_8000),
    e(0x24F3, Some(0x0150), &MAC_8000),
    e(0x24F3, Some(0x1150), &MAC_8000),
    e(0x24F4, Some(0x0030), &MAC_8000),
    e(0x24F4, Some(0x1030), &MAC_8000),
    e(0x24F3, Some(0xC010), &MAC_8000),
    e(0x24F3, Some(0xC110), &MAC_8000),
    e(0x24F3, Some(0xD010), &MAC_8000),
    e(0x24F3, Some(0xC050), &MAC_8000),
    e(0x24F3, Some(0xD050), &MAC_8000),
    e(0x24F3, Some(0xD0B0), &MAC_8000),
    e(0x24F3, Some(0xB0B0), &MAC_8000),
    e(0x24F3, Some(0x8010), &MAC_8000),
    e(0x24F3, Some(0x8110), &MAC_8000),
    e(0x24F3, Some(0x9010), &MAC_8000),
    e(0x24F3, Some(0x9110), &MAC_8000),
    e(0x24F4, Some(0x8030), &MAC_8000),
    e(0x24F4, Some(0x9030), &MAC_8000),
    e(0x24F4, Some(0xC030), &MAC_8000),
    e(0x24F4, Some(0xD030), &MAC_8000),
    e(0x24F3, Some(0x8130), &MAC_8000),
    e(0x24F3, Some(0x9130), &MAC_8000),
    e(0x24F3, Some(0x8132), &MAC_8000),
    e(0x24F3, Some(0x9132), &MAC_8000),
    e(0x24F3, Some(0x8050), &MAC_8000),
    e(0x24F3, Some(0x8150), &MAC_8000),
    e(0x24F3, Some(0x9050), &MAC_8000),
    e(0x24F3, Some(0x9150), &MAC_8000),
    e(0x24F3, Some(0x0004), &MAC_8000),
    e(0x24F3, Some(0x0044), &MAC_8000),
    e(0x24F5, Some(0x0010), &MAC_8000),
    e(0x24F6, Some(0x0030), &MAC_8000),
    e(0x24F3, Some(0x0810), &MAC_8000),
    e(0x24F3, Some(0x0910), &MAC_8000),
    e(0x24F3, Some(0x0850), &MAC_8000),
    e(0x24F3, Some(0x0950), &MAC_8000),
    e(0x24F3, Some(0x0930), &MAC_8000),
    e(0x24F3, Some(0x0000), &MAC_8000),
    e(0x24F3, Some(0x4010), &MAC_8000),
    e(0x24F3, Some(0xC030), &MAC_8000),
    e(0x24F3, Some(0xD030), &MAC_8000),
    e(0x24FD, Some(0x0010), &MAC_8000),
    e(0x24FD, Some(0x0110), &MAC_8000),
    e(0x24FD, Some(0x1110), &MAC_8000),
    e(0x24FD, Some(0x1130), &MAC_8000),
    e(0x24FD, Some(0x0130), &MAC_8000),
    e(0x24FD, Some(0x1010), &MAC_8000),
    e(0x24FD, Some(0x10D0), &MAC_8000),
    e(0x24FD, Some(0x0050), &MAC_8000),
    e(0x24FD, Some(0x0150), &MAC_8000),
    e(0x24FD, Some(0x9010), &MAC_8000),
    e(0x24FD, Some(0x8110), &MAC_8000),
    e(0x24FD, Some(0x8050), &MAC_8000),
    e(0x24FD, Some(0x8010), &MAC_8000),
    e(0x24FD, Some(0x0810), &MAC_8000),
    e(0x24FD, Some(0x9110), &MAC_8000),
    e(0x24FD, Some(0x8130), &MAC_8000),
    e(0x24FD, Some(0x0910), &MAC_8000),
    e(0x24FD, Some(0x0930), &MAC_8000),
    e(0x24FD, Some(0x0950), &MAC_8000),
    e(0x24FD, Some(0x0850), &MAC_8000),
    e(0x24FD, Some(0x1014), &MAC_8000),
    e(0x24FD, Some(0x3E02), &MAC_8000),
    e(0x24FD, Some(0x3E01), &MAC_8000),
    e(0x24FD, Some(0x1012), &MAC_8000),
    e(0x24FD, Some(0x0012), &MAC_8000),
    e(0x24FD, Some(0x0014), &MAC_8000),
    e(0x24FD, Some(0x9074), &MAC_8000),
    e(0x24FD, Some(0x1431), &MAC_8000),
    e(0x24FD, Some(0x1432), &MAC_8000),
    e(0x2526, None, &MAC_9000),
    e(0x271B, None, &MAC_9000),
    e(0x271C, None, &MAC_9000),
    e(0x30DC, None, &MAC_9560_LONG_LATENCY),
    e(0x31DC, None, &MAC_9560_SHARED_CLK),
    e(0x9DF0, None, &MAC_9560),
    e(0xA370, None, &MAC_9560),
    e(0x02F0, None, &MAC_QU),
    e(0x06F0, None, &MAC_QU),
    e(0x34F0, None, &MAC_QU_MEDIUM_LATENCY),
    e(0x3DF0, None, &MAC_QU_MEDIUM_LATENCY),
    e(0x4DF0, None, &MAC_QU_MEDIUM_LATENCY),
    e(0x43F0, None, &MAC_QU_LONG_LATENCY),
    e(0xA0F0, None, &MAC_QU_LONG_LATENCY),
    e(0x2723, None, &MAC_AX200),
    e(0x2725, None, &MAC_TY),
    e(0x7A70, None, &MAC_SO_LONG_LATENCY_IMR),
    e(0x7AF0, None, &MAC_SO),
    e(0x51F0, None, &MAC_SO_LONG_LATENCY),
    e(0x51F1, None, &MAC_SO_LONG_LATENCY_IMR),
    e(0x54F0, None, &MAC_SO_LONG_LATENCY),
    e(0x7F70, None, &MAC_SO),
    e(0x2729, None, &MAC_MA),
    e(0x7E40, None, &MAC_MA),
    e(0x272B, None, &MAC_GL),
    e(0xA840, Some(0x0000), &MAC_BZ),
    e(0xA840, Some(0x0090), &MAC_BZ),
    e(0xA840, Some(0x0094), &MAC_BZ),
    e(0xA840, Some(0x0098), &MAC_BZ),
    e(0xA840, Some(0x009C), &MAC_BZ),
    e(0xA840, Some(0x00C0), &MAC_BZ),
    e(0xA840, Some(0x00C4), &MAC_BZ),
    e(0xA840, Some(0x00E0), &MAC_BZ),
    e(0xA840, Some(0x00E4), &MAC_BZ),
    e(0xA840, Some(0x00E8), &MAC_BZ),
    e(0xA840, Some(0x00EC), &MAC_BZ),
    e(0xA840, Some(0x0100), &MAC_BZ),
    e(0xA840, Some(0x0110), &MAC_BZ),
    e(0xA840, Some(0x0114), &MAC_BZ),
    e(0xA840, Some(0x0118), &MAC_BZ),
    e(0xA840, Some(0x011C), &MAC_BZ),
    e(0xA840, Some(0x0310), &MAC_BZ),
    e(0xA840, Some(0x0314), &MAC_BZ),
    e(0xA840, Some(0x0510), &MAC_BZ),
    e(0xA840, Some(0x0A10), &MAC_BZ),
    e(0xA840, Some(0x1671), &MAC_BZ),
    e(0xA840, Some(0x1672), &MAC_BZ),
    e(0xA840, Some(0x1771), &MAC_BZ),
    e(0xA840, Some(0x1772), &MAC_BZ),
    e(0xA840, Some(0x1791), &MAC_BZ),
    e(0xA840, Some(0x1792), &MAC_BZ),
    e(0xA840, Some(0x4090), &MAC_BZ),
    e(0xA840, Some(0x40C4), &MAC_BZ),
    e(0xA840, Some(0x40E0), &MAC_BZ),
    e(0xA840, Some(0x4110), &MAC_BZ),
    e(0xA840, Some(0x4314), &MAC_BZ),
    e(0xA840, Some(0x1775), &MAC_BZ),
    e(0xA840, Some(0x1776), &MAC_BZ),
    e(0xA840, Some(0x1735), &MAC_BZ),
    e(0xA840, Some(0x1736), &MAC_BZ),
    e(0x7740, None, &MAC_BZ),
    e(0x4D40, None, &MAC_BZ),
    e(0xE440, None, &MAC_SC),
    e(0xE340, None, &MAC_SC),
    e(0xD340, None, &MAC_SC),
    e(0x6E70, None, &MAC_SC),
    e(0xD240, None, &MAC_SC),
    e(0x9327, None, &MAC_SC),
];

/// `iwl_pci_probe()`'s first stage: the `struct iwl_mac_cfg` Linux binds
/// for this function, or `None` when its table has no row (a non-Intel
/// vendor, a pre-7000 part, an unknown id).
#[must_use]
pub fn board_for(key: PciKey) -> Option<&'static MacCfg> {
    if key.id.vendor != vendor::INTEL {
        return None;
    }
    let sub = key.subsystem.device;
    PCI_TABLE
        .iter()
        .find(|e| e.matches(key.id.device, sub))
        .map(|e| e.mac)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::family::Family;
    use hw::pci::PciId;

    fn key(device: u16, sub: u16) -> PciKey {
        PciKey::new(PciId::new(vendor::INTEL, device))
            .with_subsystem(PciId::new(vendor::INTEL, sub))
    }

    #[test]
    fn table_rows_resolve_like_linux() {
        assert_eq!(PCI_TABLE.len(), 300);
        assert_eq!(
            board_for(key(0x2723, 0x0080)).unwrap().name,
            "iwl_ax200_mac_cfg"
        );
        assert_eq!(
            board_for(key(0x2725, 0x0090)).unwrap().family,
            Family::Ax210
        );
        assert_eq!(
            board_for(key(0x7A70, 0x0090)).unwrap().name,
            "iwl_so_long_latency_imr_mac_cfg"
        );
        assert_eq!(
            board_for(key(0x08B1, 0x4070)).unwrap().family,
            Family::F7000
        );
        assert_eq!(
            board_for(key(0x24F3, 0x0010)).unwrap().family,
            Family::F8000
        );
        assert_eq!(
            board_for(key(0x2526, 0x1234)).unwrap().family,
            Family::F9000
        );
        assert_eq!(board_for(key(0xA840, 0x0090)).unwrap().family, Family::Bz);
        assert_eq!(
            board_for(key(0x272b, 0x0000)).unwrap().name,
            "iwl_gl_mac_cfg"
        );
        // A Bz device id with a subsystem Linux does not list.
        assert!(board_for(key(0xA840, 0x7777)).is_none());
        // A 7000 device id with an unlisted subsystem.
        assert!(board_for(key(0x08B1, 0xFFFF)).is_none());
        // Pre-7000 (5000 series) and other vendors.
        assert!(board_for(key(0x4232, 0x1201)).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x10ec, 0x2723))).is_none());
    }

    #[test]
    fn rows_are_unique() {
        for (i, a) in PCI_TABLE.iter().enumerate() {
            for b in &PCI_TABLE[i + 1..] {
                assert!(
                    !(a.device == b.device && a.subdevice == b.subdevice),
                    "duplicate row {:04x}:{:?}",
                    a.device,
                    a.subdevice
                );
            }
        }
    }
}
