//! What the PCI id decides (Linux `ice_devids.h`, `ice_main.c`
//! `ice_pci_tbl[]`, `ice_common.c` `ice_set_mac_type()`, `ice_lib.c`
//! `ice_init_feature_support()`, `ice_controlq.h`'s expected API versions,
//! `ice.h`'s ring limits, `ice_ddp.c` `ice_get_pkg_segment_id()` /
//! `ice_get_pkg_sign_type()`).
//!
//! The E800 family has no per-device errata in Linux's table: the id picks
//! a MAC generation (a row of [`MacInfo`]) and a few feature bits. What
//! the driver learns at run time (capabilities, the scheduler's shape,
//! the port) is [`crate::ctrl::Detected`].

use hw::{PciKey, flags};

use crate::wire::ddp::{seg_type, sign_type};

/// Device ids (`ICE_DEV_ID_*`).
pub mod dev_id {
    #![allow(missing_docs)]
    pub const E810C_BACKPLANE: u16 = 0x1591;
    pub const E810C_QSFP: u16 = 0x1592;
    pub const E810C_SFP: u16 = 0x1593;
    pub const E810_XXV_BACKPLANE: u16 = 0x1599;
    pub const E810_XXV_QSFP: u16 = 0x159A;
    pub const E810_XXV_SFP: u16 = 0x159B;
    pub const E823C_BACKPLANE: u16 = 0x188A;
    pub const E823C_QSFP: u16 = 0x188B;
    pub const E823C_SFP: u16 = 0x188C;
    pub const E823C_10G_BASE_T: u16 = 0x188D;
    pub const E823C_SGMII: u16 = 0x188E;
    pub const E822C_BACKPLANE: u16 = 0x1890;
    pub const E822C_QSFP: u16 = 0x1891;
    pub const E822C_SFP: u16 = 0x1892;
    pub const E822C_10G_BASE_T: u16 = 0x1893;
    pub const E822C_SGMII: u16 = 0x1894;
    pub const E822L_BACKPLANE: u16 = 0x1897;
    pub const E822L_SFP: u16 = 0x1898;
    pub const E822L_10G_BASE_T: u16 = 0x1899;
    pub const E822L_SGMII: u16 = 0x189A;
    pub const E823L_BACKPLANE: u16 = 0x124C;
    pub const E823L_SFP: u16 = 0x124D;
    pub const E823L_10G_BASE_T: u16 = 0x124E;
    pub const E823L_1GBE: u16 = 0x124F;
    pub const E823L_QSFP: u16 = 0x151D;
    pub const E822_SI_DFLT: u16 = 0x1888;
    pub const E825C_BACKPLANE: u16 = 0x579C;
    pub const E825C_QSFP: u16 = 0x579D;
    pub const E825C_SFP: u16 = 0x579E;
    pub const E825C_SGMII: u16 = 0x579F;
    pub const E830CC_BACKPLANE: u16 = 0x12D1;
    pub const E830CC_QSFP56: u16 = 0x12D2;
    pub const E830CC_SFP: u16 = 0x12D3;
    pub const E830CC_SFP_DD: u16 = 0x12D4;
    pub const E830C_BACKPLANE: u16 = 0x12D5;
    pub const E830_XXV_BACKPLANE: u16 = 0x12DC;
    pub const E830C_QSFP: u16 = 0x12D8;
    pub const E830_XXV_QSFP: u16 = 0x12DD;
    pub const E830C_SFP: u16 = 0x12DA;
    pub const E830_XXV_SFP: u16 = 0x12DE;
    pub const E835CC_BACKPLANE: u16 = 0x1248;
    pub const E835CC_QSFP56: u16 = 0x1249;
    pub const E835CC_SFP: u16 = 0x124A;
    pub const E835C_BACKPLANE: u16 = 0x1261;
    pub const E835C_QSFP: u16 = 0x1262;
    pub const E835C_SFP: u16 = 0x1263;
    pub const E835_L_BACKPLANE: u16 = 0x1265;
    pub const E835_L_QSFP: u16 = 0x1266;
    pub const E835_L_SFP: u16 = 0x1267;
}

/// `enum ice_mac_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum MacType {
    /// `ICE_MAC_E810`.
    E810,
    /// `ICE_MAC_E830` (and the E835).
    E830,
    /// `ICE_MAC_GENERIC`: E822, E823.
    Generic,
    /// `ICE_MAC_GENERIC_3K_E825`.
    Generic3kE825,
    /// `ICE_MAC_UNKNOWN`: in the table but not typed (the E822 "SI default").
    Unknown,
}

/// What a MAC generation fixes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MacInfo {
    /// The generation.
    pub mac: MacType,
    /// Expected firmware API (`EXP_FW_API_VER_*_BY_MAC`).
    pub api: (u8, u8),
    /// The largest ring (`ICE_MAX_NUM_DESC_BY_MAC`).
    pub max_ring: u32,
    /// The ice segment type its package carries (`ice_get_pkg_segment_id()`).
    pub pkg_segment: u32,
    /// The signature type it accepts (`ice_get_pkg_sign_type()`).
    pub pkg_sign: u32,
    /// Link status data length (`ice_get_link_status_datalen()`).
    pub link_status_len: usize,
    /// It has the sideband queue (`ice_is_sbq_supported()`).
    pub sideband: bool,
}

impl MacInfo {
    /// The row for a generation.
    #[must_use]
    pub const fn of(mac: MacType) -> Self {
        let e830 = matches!(mac, MacType::E830);
        Self {
            mac,
            api: if e830 { (1, 7) } else { (1, 5) },
            max_ring: if e830 { 8096 } else { 8160 },
            pkg_segment: if e830 {
                seg_type::ICE_E830
            } else {
                seg_type::ICE_E810
            },
            pkg_sign: match mac {
                MacType::E830 => sign_type::RSA3K_SBB,
                MacType::Generic3kE825 => sign_type::RSA3K_E825,
                _ => sign_type::RSA2K,
            },
            link_status_len: if e830 {
                crate::wire::link::LS_DATA_V2
            } else {
                crate::wire::link::LS_DATA_V1
            },
            sideband: matches!(mac, MacType::Generic | MacType::Generic3kE825),
        }
    }
}

flags! {
    /// Features the id grants (`enum ice_feature`, set by
    /// `ice_init_feature_support()` from the id and MAC type; the netlist
    /// probes Linux adds on top are run-time findings).
    pub struct Features(u32) {
        /// DSCP-based QoS (E810).
        DSCP = 0, "ICE_F_DSCP";
        /// A recovered clock on the PHY (E825).
        PHY_RCLK = 1, "ICE_F_PHY_RCLK";
        /// Mailbox message limits (E830).
        MBX_LIMIT = 2, "ICE_F_MBX_LIMIT";
        /// Generic checksum (E830).
        GCS = 3, "ICE_F_GCS";
        /// Tx time-based scheduling (E830).
        TXTIME = 4, "ICE_F_TXTIME";
    }
}

/// The board an id binds: its MAC row and features.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Board {
    /// The MAC generation's row.
    pub info: MacInfo,
    /// The features.
    pub features: Features,
}

/// `ice_set_mac_type()`.
#[allow(clippy::wildcard_imports)] // the id table reads as Linux's switch
#[must_use]
pub const fn mac_type(device: u16) -> Option<MacType> {
    use dev_id::*;
    Some(match device {
        E810C_BACKPLANE | E810C_QSFP | E810C_SFP | E810_XXV_BACKPLANE | E810_XXV_QSFP
        | E810_XXV_SFP => MacType::E810,
        E823C_10G_BASE_T | E823C_BACKPLANE | E823C_QSFP | E823C_SFP | E823C_SGMII
        | E822C_10G_BASE_T | E822C_BACKPLANE | E822C_QSFP | E822C_SFP | E822C_SGMII
        | E822L_10G_BASE_T | E822L_BACKPLANE | E822L_SFP | E822L_SGMII | E823L_10G_BASE_T
        | E823L_1GBE | E823L_BACKPLANE | E823L_QSFP | E823L_SFP => MacType::Generic,
        E825C_BACKPLANE | E825C_QSFP | E825C_SFP | E825C_SGMII => MacType::Generic3kE825,
        E830CC_BACKPLANE | E830CC_QSFP56 | E830CC_SFP | E830CC_SFP_DD | E830C_BACKPLANE
        | E830_XXV_BACKPLANE | E830C_QSFP | E830_XXV_QSFP | E830C_SFP | E830_XXV_SFP
        | E835CC_BACKPLANE | E835CC_QSFP56 | E835CC_SFP | E835C_BACKPLANE | E835C_QSFP
        | E835C_SFP | E835_L_BACKPLANE | E835_L_QSFP | E835_L_SFP => MacType::E830,
        E822_SI_DFLT => MacType::Unknown,
        _ => return None,
    })
}

/// `ice_init_feature_support()`'s id- and MAC-keyed part.
#[allow(clippy::wildcard_imports)]
#[must_use]
pub const fn features_for(device: u16, mac: MacType) -> Features {
    use dev_id::*;
    let mut f = match device {
        E810C_BACKPLANE | E810C_QSFP | E810C_SFP | E810_XXV_BACKPLANE | E810_XXV_QSFP
        | E810_XXV_SFP => Features::DSCP,
        _ => Features::NONE,
    };
    if matches!(mac, MacType::Generic3kE825) {
        f = f.with(Features::PHY_RCLK);
    }
    if matches!(mac, MacType::E830) {
        f = f
            .with(Features::MBX_LIMIT)
            .with(Features::GCS)
            .with(Features::TXTIME);
    }
    f
}

/// `ice_pci_tbl[]`: the board for an Intel id in the table, `None`
/// otherwise.
#[must_use]
pub const fn board_for(key: PciKey) -> Option<Board> {
    if key.id.vendor != hw::pci::vendor::INTEL {
        return None;
    }
    let Some(mac) = mac_type(key.id.device) else {
        return None;
    };
    Some(Board {
        info: MacInfo::of(mac),
        features: features_for(key.id.device, mac),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::PciId;

    #[test]
    fn table_rows() {
        let b = board_for(PciKey::new(PciId::new(0x8086, dev_id::E810C_QSFP))).unwrap();
        assert_eq!(b.info.mac, MacType::E810);
        assert!(b.features.contains(Features::DSCP));
        assert_eq!(b.info.api, (1, 5));
        let e = board_for(PciKey::new(PciId::new(0x8086, dev_id::E830CC_SFP))).unwrap();
        assert_eq!(
            (e.info.mac, e.info.max_ring, e.info.api),
            (MacType::E830, 8096, (1, 7))
        );
        assert!(e.features.contains(Features::TXTIME));
        let g = board_for(PciKey::new(PciId::new(0x8086, dev_id::E823L_SFP))).unwrap();
        assert!(g.info.sideband);
        assert!(board_for(PciKey::new(PciId::new(0x8086, 0x10FB))).is_none());
        assert!(board_for(PciKey::new(PciId::new(0x15b3, dev_id::E810C_SFP))).is_none());
    }
}
