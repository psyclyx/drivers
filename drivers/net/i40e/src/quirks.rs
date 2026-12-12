//! What Linux knows about each device: `i40e_pci_tbl`, `i40e_set_mac_type()`
//! and the firmware-API-dependent capability bits of `i40e_set_hw_caps()`.
//!
//! The PCI id selects the MAC (resolved once in [`Config::for_pci`](crate::Config::for_pci));
//! the capability bits depend on the firmware's API version, which the
//! driver learns from the first Admin Queue command, so they are a
//! run-time finding ([`Detected::caps`](crate::ctrl::Detected)) computed
//! once by [`hw_caps`] and never mutated.

use hw::{PciId, PciKey, flags};

use crate::wire::cmd::FwVersion;

/// `PCI_VENDOR_ID_INTEL`.
pub const VENDOR_INTEL: u16 = 0x8086;

/// Device ids (`i40e_devids.h`).
pub mod dev_id {
    /// `I40E_DEV_ID_X710_N3000`.
    pub const X710_N3000: u16 = 0x0CF8;
    /// `I40E_DEV_ID_XXV710_N3000`.
    pub const XXV710_N3000: u16 = 0x0D58;
    /// `I40E_DEV_ID_SFP_XL710`.
    pub const SFP_XL710: u16 = 0x1572;
    /// `I40E_DEV_ID_QEMU`.
    pub const QEMU: u16 = 0x1574;
    /// `I40E_DEV_ID_KX_B`.
    pub const KX_B: u16 = 0x1580;
    /// `I40E_DEV_ID_KX_C`.
    pub const KX_C: u16 = 0x1581;
    /// `I40E_DEV_ID_QSFP_A`.
    pub const QSFP_A: u16 = 0x1583;
    /// `I40E_DEV_ID_QSFP_B`.
    pub const QSFP_B: u16 = 0x1584;
    /// `I40E_DEV_ID_QSFP_C`.
    pub const QSFP_C: u16 = 0x1585;
    /// `I40E_DEV_ID_10G_BASE_T`.
    pub const BASE_T_10G: u16 = 0x1586;
    /// `I40E_DEV_ID_20G_KR2`.
    pub const KR2_20G: u16 = 0x1587;
    /// `I40E_DEV_ID_20G_KR2_A`.
    pub const KR2_20G_A: u16 = 0x1588;
    /// `I40E_DEV_ID_10G_BASE_T4`.
    pub const BASE_T4_10G: u16 = 0x1589;
    /// `I40E_DEV_ID_25G_B`.
    pub const B_25G: u16 = 0x158A;
    /// `I40E_DEV_ID_25G_SFP28`.
    pub const SFP28_25G: u16 = 0x158B;
    /// `I40E_DEV_ID_10G_BASE_T_BC`.
    pub const BASE_T_BC_10G: u16 = 0x15FF;
    /// `I40E_DEV_ID_10G_B` (shared with ipw2200: matched by class).
    pub const B_10G: u16 = 0x104F;
    /// `I40E_DEV_ID_10G_SFP`.
    pub const SFP_10G: u16 = 0x104E;
    /// `I40E_DEV_ID_5G_BASE_T_BC` (in `i40e_set_mac_type()`, not the table).
    pub const BASE_T_BC_5G: u16 = 0x101F;
    /// `I40E_DEV_ID_1G_BASE_T_BC`.
    pub const BASE_T_BC_1G: u16 = 0x0DD2;
    /// `I40E_DEV_ID_KX_X722`.
    pub const KX_X722: u16 = 0x37CE;
    /// `I40E_DEV_ID_QSFP_X722`.
    pub const QSFP_X722: u16 = 0x37CF;
    /// `I40E_DEV_ID_SFP_X722`.
    pub const SFP_X722: u16 = 0x37D0;
    /// `I40E_DEV_ID_1G_BASE_T_X722`.
    pub const BASE_T_1G_X722: u16 = 0x37D1;
    /// `I40E_DEV_ID_10G_BASE_T_X722`.
    pub const BASE_T_10G_X722: u16 = 0x37D2;
    /// `I40E_DEV_ID_SFP_I_X722`.
    pub const SFP_I_X722: u16 = 0x37D3;
    /// `I40E_DEV_ID_SFP_X722_A`.
    pub const SFP_X722_A: u16 = 0x0DDA;
}

/// `enum i40e_mac_type`, the two Linux binds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MacType {
    /// X710/XL710/XXV710 (`I40E_MAC_XL710`, "Fortville").
    Xl710,
    /// X722 (`I40E_MAC_X722`, the C620 chipset's MAC).
    X722,
}

/// What a PCI id selects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BoardInfo {
    /// The MAC.
    pub mac: MacType,
    /// `I40E_MAX_NUM_DESCRIPTORS_XL710` (8160) or `I40E_MAX_NUM_DESCRIPTORS`
    /// (4096): `i40e_get_max_num_descriptors()`.
    pub max_ring: u32,
    /// `I40E_FW_API_VERSION_MINOR_X710` / `_X722`: the newest minor this
    /// driver was written against (`I40E_FW_MINOR_VERSION()`).
    pub api_minor: u16,
}

/// `I40E_FW_API_VERSION_MAJOR`.
pub const FW_API_VERSION_MAJOR: u16 = 1;

const XL710: BoardInfo = BoardInfo {
    mac: MacType::Xl710,
    max_ring: 8160,
    api_minor: 0x000F,
};
const X722: BoardInfo = BoardInfo {
    mac: MacType::X722,
    max_ring: 4096,
    api_minor: 0x000C,
};

/// `i40e_pci_tbl` (with the class match on `I40E_DEV_ID_10G_B`) and
/// `i40e_set_mac_type()`: the board for `key`, or `None` if Linux would
/// not bind.
#[must_use]
pub fn board_for(key: PciKey) -> Option<BoardInfo> {
    use dev_id::{
        B_10G, B_25G, BASE_T_1G_X722, BASE_T_10G, BASE_T_10G_X722, BASE_T_BC_1G, BASE_T_BC_10G,
        BASE_T4_10G, KR2_20G, KR2_20G_A, KX_B, KX_C, KX_X722, QEMU, QSFP_A, QSFP_B, QSFP_C,
        QSFP_X722, SFP_10G, SFP_I_X722, SFP_X722, SFP_X722_A, SFP_XL710, SFP28_25G, X710_N3000,
        XXV710_N3000,
    };
    if key.id.vendor != VENDOR_INTEL {
        return None;
    }
    match key.id.device {
        // PCI_CLASS_NETWORK_ETHERNET << 8 under mask 0xffff00.
        B_10G => (key.class & 0xFF_FF00 == 0x02_0000).then_some(XL710),
        SFP_XL710 | QEMU | KX_B | KX_C | QSFP_A | QSFP_B | QSFP_C | BASE_T_BC_1G | BASE_T_10G
        | BASE_T4_10G | BASE_T_BC_10G | SFP_10G | KR2_20G | KR2_20G_A | X710_N3000
        | XXV710_N3000 | B_25G | SFP28_25G => Some(XL710),
        KX_X722 | QSFP_X722 | SFP_X722 | BASE_T_1G_X722 | BASE_T_10G_X722 | SFP_I_X722
        | SFP_X722_A => Some(X722),
        _ => None,
    }
}

/// The PCI id of a device (models, tests).
#[must_use]
pub const fn pci_id(device: u16) -> PciId {
    PciId::new(VENDOR_INTEL, device)
}

flags! {
    /// `I40E_HW_CAP_*` that this driver reads or reports
    /// (`enum i40e_hw_caps`'s positions are Linux's private enum; these
    /// are this crate's).
    pub struct HwCaps(u32) {
        /// PHY registers through the AQ (`I40E_HW_CAP_AQ_PHY_ACCESS`).
        AQ_PHY_ACCESS = 0, "I40E_HW_CAP_AQ_PHY_ACCESS";
        /// The firmware LLDP agent can be stopped.
        FW_LLDP_STOPPABLE = 1, "I40E_HW_CAP_FW_LLDP_STOPPABLE";
        /// Receive (not drop) 802.1ad frames; `set_switch_config` carries tags.
        DOT1AD = 2, "I40E_HW_CAP_802_1AD";
        /// Geneve offload.
        GENEVE_OFFLOAD = 3, "I40E_HW_CAP_GENEVE_OFFLOAD";
        /// Restart autonegotiation at probe (firmware before 4.33).
        RESTART_AUTONEG = 4, "I40E_HW_CAP_RESTART_AUTONEG";
        /// No DCB (firmware before 4.33).
        NO_DCB_SUPPORT = 5, "I40E_HW_CAP_NO_DCB_SUPPORT";
        /// Stop the firmware LLDP agent at probe (firmware before 4.3).
        STOP_FW_LLDP = 6, "I40E_HW_CAP_STOP_FW_LLDP";
        /// The set-LLDP-MIB command.
        USE_SET_LLDP_MIB = 7, "I40E_HW_CAP_USE_SET_LLDP_MIB";
        /// PTP over L4.
        PTP_L4 = 8, "I40E_HW_CAP_PTP_L4";
        /// Shadow RAM reads through the AQ (`I40E_HW_CAP_AQ_SRCTL_ACCESS_ENABLE`).
        AQ_SRCTL_ACCESS = 9, "I40E_HW_CAP_AQ_SRCTL_ACCESS_ENABLE";
        /// NVM reads must hold the NVM resource.
        NVM_READ_REQUIRES_LOCK = 10, "I40E_HW_CAP_NVM_READ_REQUIRES_LOCK";
        /// RSS through the AQ (X722).
        RSS_AQ = 11, "I40E_HW_CAP_RSS_AQ";
        /// 128-queue RSS (X722).
        QP_RSS_128 = 12, "I40E_HW_CAP_128_QP_RSS";
        /// ATR eviction (X722).
        ATR_EVICT = 13, "I40E_HW_CAP_ATR_EVICT";
        /// Write-back on ITR (X722).
        WB_ON_ITR = 14, "I40E_HW_CAP_WB_ON_ITR";
        /// Multiple TCP/UDP RSS packet types (X722).
        MULTI_TCP_UDP_RSS_PCTYPE = 15, "I40E_HW_CAP_MULTI_TCP_UDP_RSS_PCTYPE";
        /// No PCI link check (X722).
        NO_PCI_LINK_CHECK = 16, "I40E_HW_CAP_NO_PCI_LINK_CHECK";
        /// Wake on multicast magic packet (X722).
        WOL_MC_MAGIC_PKT_WAKE = 17, "I40E_HW_CAP_WOL_MC_MAGIC_PKT_WAKE";
        /// Outer UDP checksum (X722).
        OUTER_UDP_CSUM = 18, "I40E_HW_CAP_OUTER_UDP_CSUM";
        /// FEC requests (X722, API 1.10).
        X722_FEC_REQUEST = 19, "I40E_HW_CAP_X722_FEC_REQUEST";
        /// Persistent firmware LLDP setting (API 1.8).
        FW_LLDP_PERSISTENT = 20, "I40E_HW_CAP_FW_LLDP_PERSISTENT";
        /// Extended PHY access (API 1.9).
        AQ_PHY_ACCESS_EXTENDED = 21, "I40E_HW_CAP_AQ_PHY_ACCESS_EXTENDED";
    }
}

/// `i40e_set_hw_caps()` for a MAC and the firmware's versions. The X722
/// `ATR_EVICT` register check (`GLQF_FDEVICTENA`) is not made: this
/// driver does not use flow director.
#[must_use]
pub const fn hw_caps(mac: MacType, fw: &FwVersion) -> HwCaps {
    let mut c = HwCaps::NONE;
    match mac {
        MacType::Xl710 => {
            if fw.api_ge(1, 7) {
                c = c
                    .with(HwCaps::AQ_PHY_ACCESS)
                    .with(HwCaps::FW_LLDP_STOPPABLE)
                    .with(HwCaps::DOT1AD);
            }
            if fw.api_ge(1, 5) {
                c = c.with(HwCaps::GENEVE_OFFLOAD);
            }
            if fw.fw_lt(4, 33) {
                c = c.with(HwCaps::RESTART_AUTONEG).with(HwCaps::NO_DCB_SUPPORT);
            }
            if fw.fw_lt(4, 3) {
                c = c.with(HwCaps::STOP_FW_LLDP);
            }
            if fw.fw_ge(4, 40) {
                c = c.with(HwCaps::USE_SET_LLDP_MIB);
            }
            if fw.fw_ge(6, 0) {
                c = c.with(HwCaps::PTP_L4);
            }
        }
        MacType::X722 => {
            c = c
                .with(HwCaps::AQ_SRCTL_ACCESS)
                .with(HwCaps::NVM_READ_REQUIRES_LOCK)
                .with(HwCaps::RSS_AQ)
                .with(HwCaps::QP_RSS_128)
                .with(HwCaps::ATR_EVICT)
                .with(HwCaps::WB_ON_ITR)
                .with(HwCaps::MULTI_TCP_UDP_RSS_PCTYPE)
                .with(HwCaps::NO_PCI_LINK_CHECK)
                .with(HwCaps::USE_SET_LLDP_MIB)
                .with(HwCaps::GENEVE_OFFLOAD)
                .with(HwCaps::PTP_L4)
                .with(HwCaps::WOL_MC_MAGIC_PKT_WAKE)
                .with(HwCaps::OUTER_UDP_CSUM);
            if fw.api_ge(1, 6) {
                c = c.with(HwCaps::FW_LLDP_STOPPABLE);
            }
            if fw.api_ge(1, 9) {
                c = c.with(HwCaps::AQ_PHY_ACCESS);
            }
            if fw.api_ge(1, 10) {
                c = c.with(HwCaps::X722_FEC_REQUEST);
            }
        }
    }
    if fw.api_ge(1, 5) {
        c = c.with(HwCaps::NVM_READ_REQUIRES_LOCK);
    }
    if fw.api_ge(1, 7) {
        c = c.with(HwCaps::DOT1AD);
    }
    if fw.api_ge(1, 8) {
        c = c.with(HwCaps::FW_LLDP_PERSISTENT);
    }
    if fw.api_ge(1, 9) {
        c = c.with(HwCaps::AQ_PHY_ACCESS_EXTENDED);
    }
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_binds_what_linux_binds() {
        let k = |d| PciKey::new(pci_id(d));
        assert_eq!(
            board_for(k(dev_id::SFP_XL710)).map(|b| b.mac),
            Some(MacType::Xl710)
        );
        assert_eq!(
            board_for(k(dev_id::SFP_X722)).map(|b| b.mac),
            Some(MacType::X722)
        );
        assert_eq!(board_for(k(0x10FB)), None);
        // 10G_B only with the Ethernet class (ipw2200 shares the id).
        assert_eq!(board_for(k(dev_id::B_10G)), None);
        assert!(board_for(k(dev_id::B_10G).with_class(0x02_0000)).is_some());
        assert_eq!(
            board_for(PciKey::new(PciId::new(0x15b3, dev_id::SFP_XL710))),
            None
        );
    }

    #[test]
    fn caps_follow_i40e_set_hw_caps() {
        let fw = |fm, fn_, am, an| FwVersion {
            fw_major: fm,
            fw_minor: fn_,
            api_major: am,
            api_minor: an,
            ..FwVersion::default()
        };
        let old = hw_caps(MacType::Xl710, &fw(4, 2, 1, 4));
        assert!(old.contains(HwCaps::STOP_FW_LLDP) && old.contains(HwCaps::RESTART_AUTONEG));
        assert!(!old.contains(HwCaps::NVM_READ_REQUIRES_LOCK));
        let new = hw_caps(MacType::Xl710, &fw(9, 20, 1, 15));
        assert!(new.contains(HwCaps::NVM_READ_REQUIRES_LOCK) && new.contains(HwCaps::DOT1AD));
        assert!(!new.contains(HwCaps::AQ_SRCTL_ACCESS));
        let x = hw_caps(MacType::X722, &fw(6, 0, 1, 8));
        assert!(x.contains(HwCaps::AQ_SRCTL_ACCESS) && x.contains(HwCaps::FW_LLDP_STOPPABLE));
        assert!(!x.contains(HwCaps::X722_FEC_REQUEST));
    }
}
