//! The admin queue commands ice uses (`ice_adminq_cmd.h` `enum
//! ice_adminq_opc`) and the Get Version answer. The descriptor itself
//! (`struct libie_aq_desc`, the format i40e, ice and idpf share), its
//! flags and return codes, and the generic opcodes are
//! [`libie`]'s ([`libie::Desc`], [`libie::opc`]).

use libie::Desc;

/// Command opcodes (`enum ice_adminq_opc`; the generic ones are [`libie::opc`]).
pub mod opc {
    /// Set port parameters (direct).
    pub const SET_PORT_PARAMS: u16 = 0x0203;
    /// Set VLAN mode parameters (indirect).
    pub const SET_VLAN_MODE: u16 = 0x020C;
    /// Get VLAN mode parameters (indirect).
    pub const GET_VLAN_MODE: u16 = 0x020D;
    /// Add (or update) switch recipes (indirect).
    pub const ADD_RECIPE: u16 = 0x0290;
    /// Get switch recipes (indirect).
    pub const GET_RECIPE: u16 = 0x0292;
    /// Read the station addresses (indirect).
    pub const MANAGE_MAC_READ: u16 = 0x0107;
    /// Leave PXE mode (direct).
    pub const CLEAR_PXE_MODE: u16 = 0x0110;
    /// Get the switch configuration (indirect).
    pub const GET_SW_CFG: u16 = 0x0200;
    /// Add a VSI (indirect).
    pub const ADD_VSI: u16 = 0x0210;
    /// Update a VSI (indirect).
    pub const UPDATE_VSI: u16 = 0x0211;
    /// Free a VSI (indirect).
    pub const FREE_VSI: u16 = 0x0213;
    /// Add switch rules (indirect).
    pub const ADD_SW_RULES: u16 = 0x02A0;
    /// Remove switch rules (indirect).
    pub const REMOVE_SW_RULES: u16 = 0x02A2;
    /// Clear the PF's configuration (direct).
    pub const CLEAR_PF_CFG: u16 = 0x02A4;
    /// Get the default Tx scheduler topology (indirect).
    pub const GET_DFLT_TOPO: u16 = 0x0400;
    /// Add scheduler elements (indirect).
    pub const ADD_SCHED_ELEMS: u16 = 0x0401;
    /// Delete scheduler elements (indirect).
    pub const DELETE_SCHED_ELEMS: u16 = 0x040F;
    /// Query the scheduler resources of this PF (indirect).
    pub const QUERY_SCHED_RES: u16 = 0x0412;
    /// Get PHY capabilities (indirect).
    pub const GET_PHY_CAPS: u16 = 0x0600;
    /// Set PHY configuration (indirect).
    pub const SET_PHY_CFG: u16 = 0x0601;
    /// Set MAC configuration (direct).
    pub const SET_MAC_CFG: u16 = 0x0603;
    /// Restart autonegotiation (direct).
    pub const RESTART_AN: u16 = 0x0605;
    /// Get link status (also the link status event).
    pub const GET_LINK_STATUS: u16 = 0x0607;
    /// Set the link event mask (direct).
    pub const SET_EVENT_MASK: u16 = 0x0613;
    /// Read the NVM (indirect).
    pub const NVM_READ: u16 = 0x0701;
    /// A message from a VF, on the mailbox.
    pub const MBX_SEND_MSG_TO_PF: u16 = 0x0801;
    /// A message to a VF, on the mailbox.
    pub const MBX_SEND_MSG_TO_VF: u16 = 0x0802;
    /// Set the RSS key (indirect).
    pub const SET_RSS_KEY: u16 = 0x0B02;
    /// Set the RSS lookup table (indirect).
    pub const SET_RSS_LUT: u16 = 0x0B03;
    /// Get the RSS key (indirect).
    pub const GET_RSS_KEY: u16 = 0x0B04;
    /// Get the RSS lookup table (indirect).
    pub const GET_RSS_LUT: u16 = 0x0B05;
    /// Add Tx LAN queues (indirect).
    pub const ADD_TXQS: u16 = 0x0C30;
    /// Disable Tx LAN queues (indirect).
    pub const DIS_TXQS: u16 = 0x0C31;
    /// Download a package buffer (indirect).
    pub const DOWNLOAD_PKG: u16 = 0x0C40;
    /// Upload a package section (indirect).
    pub const UPLOAD_SECTION: u16 = 0x0C41;
    /// Update the package (indirect).
    pub const UPDATE_PKG: u16 = 0x0C42;
    /// Get the package info list (indirect).
    pub const GET_PKG_INFO_LIST: u16 = 0x0C43;
    /// LAN queue overflow event.
    pub const EVENT_LAN_OVERFLOW: u16 = 0x1001;
}

/// `struct libie_aqc_get_ver` (response of [`libie::opc::GET_VER`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Version {
    /// ROM version.
    pub rom_ver: u32,
    /// Firmware build.
    pub fw_build: u32,
    /// Firmware branch.
    pub fw_branch: u8,
    /// Firmware major.
    pub fw_major: u8,
    /// Firmware minor.
    pub fw_minor: u8,
    /// Firmware patch.
    pub fw_patch: u8,
    /// API branch.
    pub api_branch: u8,
    /// API major.
    pub api_major: u8,
    /// API minor.
    pub api_minor: u8,
    /// API patch.
    pub api_patch: u8,
}

impl Version {
    /// From the completed descriptor's parameters.
    #[must_use]
    pub const fn from_desc(d: &Desc) -> Self {
        Self {
            rom_ver: d.p32(0),
            fw_build: d.p32(4),
            fw_branch: d.p8(8),
            fw_major: d.p8(9),
            fw_minor: d.p8(10),
            fw_patch: d.p8(11),
            api_branch: d.p8(12),
            api_major: d.p8(13),
            api_minor: d.p8(14),
            api_patch: d.p8(15),
        }
    }
    /// Into a completion's parameters (models).
    #[must_use]
    pub const fn to_desc(&self, d: Desc) -> Desc {
        d.with_p32(0, self.rom_ver)
            .with_p32(4, self.fw_build)
            .with_p8(8, self.fw_branch)
            .with_p8(9, self.fw_major)
            .with_p8(10, self.fw_minor)
            .with_p8(11, self.fw_patch)
            .with_p8(12, self.api_branch)
            .with_p8(13, self.api_major)
            .with_p8(14, self.api_minor)
            .with_p8(15, self.api_patch)
    }
}

/// What `ice_aq_ver_check()` concludes from the API version firmware
/// reports against the one the driver expects.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApiCheck {
    /// Major and minor within two of what is expected.
    Expected,
    /// Same major, minor more than two ahead: "detected a newer version
    /// of the NVM image" (load anyway).
    NewerMinor,
    /// Older than expected: "Please update the NVM image" (load anyway).
    Older,
    /// A newer major version: "the driver for the device stopped" (refuse).
    NewerMajor,
}

/// `ice_aq_ver_check()`.
#[must_use]
pub const fn api_check(major: u8, minor: u8, exp_major: u8, exp_minor: u8) -> ApiCheck {
    if major > exp_major {
        ApiCheck::NewerMajor
    } else if major == exp_major {
        if minor as u16 > exp_minor as u16 + 2 {
            ApiCheck::NewerMinor
        } else if (minor as u16 + 2) < exp_minor as u16 {
            ApiCheck::Older
        } else {
            ApiCheck::Expected
        }
    } else {
        ApiCheck::Older
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn api_check_follows_ice_aq_ver_check() {
        assert_eq!(api_check(1, 5, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(1, 7, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(1, 8, 1, 5), ApiCheck::NewerMinor);
        assert_eq!(api_check(1, 2, 1, 5), ApiCheck::Older);
        assert_eq!(api_check(1, 3, 1, 5), ApiCheck::Expected);
        assert_eq!(api_check(0, 9, 1, 5), ApiCheck::Older);
        assert_eq!(api_check(2, 0, 1, 5), ApiCheck::NewerMajor);
    }

    proptest! {
        #[test]
        fn version_roundtrips(rom: u32, build: u32, b: [u8; 8]) {
            let v = Version { rom_ver: rom, fw_build: build, fw_branch: b[0], fw_major: b[1], fw_minor: b[2], fw_patch: b[3], api_branch: b[4], api_major: b[5], api_minor: b[6], api_patch: b[7] };
            prop_assert_eq!(Version::from_desc(&v.to_desc(Desc::direct(libie::opc::GET_VER))), v);
        }
    }
}
