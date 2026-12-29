//! The PQI configuration table the firmware keeps in BAR 0
//! (`struct pqi_config_table` and its sections, `pqi_process_config_table()`)
//! and the firmware feature negotiation over it
//! (`pqi_process_firmware_features()`).
//!
//! Linux copies the table out of the BAR and walks the copy, trusting
//! each `next_section_offset`; here the walk reads the BAR in place,
//! stops at an offset outside the table and after [`MAX_SECTIONS`]
//! sections, so a corrupt table cannot send it in circles or out of the
//! window.

use hw::ByteSource;

/// `PQI_CONFIG_TABLE_SIGNATURE`.
pub const PQI_CONFIG_TABLE_SIGNATURE: [u8; 8] = *b"CFGTABLE";
/// `PQI_CONFIG_TABLE_SECTION_GENERAL_INFO`.
pub const SECTION_GENERAL_INFO: u16 = 0;
/// `PQI_CONFIG_TABLE_SECTION_FIRMWARE_FEATURES`.
pub const SECTION_FIRMWARE_FEATURES: u16 = 1;
/// `PQI_CONFIG_TABLE_SECTION_FIRMWARE_ERRATA`.
pub const SECTION_FIRMWARE_ERRATA: u16 = 2;
/// `PQI_CONFIG_TABLE_SECTION_DEBUG`.
pub const SECTION_DEBUG: u16 = 3;
/// `PQI_CONFIG_TABLE_SECTION_HEARTBEAT`.
pub const SECTION_HEARTBEAT: u16 = 4;
/// `PQI_CONFIG_TABLE_SECTION_SOFT_RESET`.
pub const SECTION_SOFT_RESET: u16 = 5;
/// Sections the walk visits at most (the specification defines six).
pub const MAX_SECTIONS: u32 = 16;
/// `PQI_FIRMWARE_FEATURE_MAXIMUM`: the highest feature bit this driver
/// knows, written to `host_max_known_feature`.
pub const PQI_FIRMWARE_FEATURE_MAXIMUM: u16 = 22;
/// Bytes of feature bits this driver reads and requests (bits 0..24).
pub const FEATURE_BYTES: usize = 3;

hw::flags! {
    /// `PQI_FIRMWARE_FEATURE_*`: bit `n` is feature `n`.
    pub struct Features(u32) {
        /// Online firmware activation.
        OFA = 0, "PQI_FIRMWARE_FEATURE_OFA";
        /// Serial management protocol pass-through.
        SMP = 1, "PQI_FIRMWARE_FEATURE_SMP";
        /// `host_max_known_feature` follows the feature bytes.
        MAX_KNOWN_FEATURE = 2, "PQI_FIRMWARE_FEATURE_MAX_KNOWN_FEATURE";
        /// RAID 0 read bypass.
        RAID_0_READ_BYPASS = 3, "PQI_FIRMWARE_FEATURE_RAID_0_READ_BYPASS";
        /// RAID 1 read bypass.
        RAID_1_READ_BYPASS = 4, "PQI_FIRMWARE_FEATURE_RAID_1_READ_BYPASS";
        /// RAID 5 read bypass.
        RAID_5_READ_BYPASS = 5, "PQI_FIRMWARE_FEATURE_RAID_5_READ_BYPASS";
        /// RAID 6 read bypass.
        RAID_6_READ_BYPASS = 6, "PQI_FIRMWARE_FEATURE_RAID_6_READ_BYPASS";
        /// RAID 0 write bypass.
        RAID_0_WRITE_BYPASS = 7, "PQI_FIRMWARE_FEATURE_RAID_0_WRITE_BYPASS";
        /// RAID 1 write bypass (`enable_r1_writes`).
        RAID_1_WRITE_BYPASS = 8, "PQI_FIRMWARE_FEATURE_RAID_1_WRITE_BYPASS";
        /// RAID 5 write bypass (`enable_r5_writes`).
        RAID_5_WRITE_BYPASS = 9, "PQI_FIRMWARE_FEATURE_RAID_5_WRITE_BYPASS";
        /// RAID 6 write bypass (`enable_r6_writes`).
        RAID_6_WRITE_BYPASS = 10, "PQI_FIRMWARE_FEATURE_RAID_6_WRITE_BYPASS";
        /// The new soft reset handshake.
        SOFT_RESET_HANDSHAKE = 11, "PQI_FIRMWARE_FEATURE_SOFT_RESET_HANDSHAKE";
        /// Unique SATA WWNs (not requested by Linux).
        UNIQUE_SATA_WWN = 12, "PQI_FIRMWARE_FEATURE_UNIQUE_SATA_WWN";
        /// The RAID path IU's `timeout` field is honoured.
        RAID_IU_TIMEOUT = 13, "PQI_FIRMWARE_FEATURE_RAID_IU_TIMEOUT";
        /// The TMF IU's `timeout` field is honoured.
        TMF_IU_TIMEOUT = 14, "PQI_FIRMWARE_FEATURE_TMF_IU_TIMEOUT";
        /// RAID bypass on encrypted NVMe volumes.
        RAID_BYPASS_ON_ENCRYPTED_NVME = 15, "PQI_FIRMWARE_FEATURE_RAID_BYPASS_ON_ENCRYPTED_NVME";
        /// Unique WWIDs in REPORT PHYSICAL LUNS (not requested by Linux).
        UNIQUE_WWID_IN_REPORT_PHYS_LUN = 16, "PQI_FIRMWARE_FEATURE_UNIQUE_WWID_IN_REPORT_PHYS_LUN";
        /// Firmware triage (the shutdown reason register).
        FW_TRIAGE = 17, "PQI_FIRMWARE_FEATURE_FW_TRIAGE";
        /// REPORT PHYSICAL LUNS extended formats 4 and 5 (16-byte WWIDs).
        RPL_EXTENDED_FORMAT_4_5 = 18, "PQI_FIRMWARE_FEATURE_RPL_EXTENDED_FORMAT_4_5";
        /// Multi-LUN physical devices.
        MULTI_LUN_DEVICE_SUPPORT = 21, "PQI_FIRMWARE_FEATURE_MULTI_LUN_DEVICE_SUPPORT";
        /// Controller data logging.
        CTRL_LOGGING = 22, "PQI_FIRMWARE_FEATURE_CTRL_LOGGING";
    }
}

impl Features {
    /// The rows of Linux's `pqi_firmware_features[]`: what it requests
    /// when the firmware supports them.
    pub const LINUX: Self = Self(
        Self::OFA.0
            | Self::SMP.0
            | Self::MAX_KNOWN_FEATURE.0
            | Self::RAID_0_READ_BYPASS.0
            | Self::RAID_1_READ_BYPASS.0
            | Self::RAID_5_READ_BYPASS.0
            | Self::RAID_6_READ_BYPASS.0
            | Self::RAID_0_WRITE_BYPASS.0
            | Self::RAID_1_WRITE_BYPASS.0
            | Self::RAID_5_WRITE_BYPASS.0
            | Self::RAID_6_WRITE_BYPASS.0
            | Self::SOFT_RESET_HANDSHAKE.0
            | Self::RAID_IU_TIMEOUT.0
            | Self::TMF_IU_TIMEOUT.0
            | Self::RAID_BYPASS_ON_ENCRYPTED_NVME.0
            | Self::FW_TRIAGE.0
            | Self::RPL_EXTENDED_FORMAT_4_5.0
            | Self::MULTI_LUN_DEVICE_SUPPORT.0
            | Self::CTRL_LOGGING.0,
    );

    /// From up to [`FEATURE_BYTES`] bytes of a feature bitmap.
    #[must_use]
    pub const fn from_bytes(b: [u8; FEATURE_BYTES]) -> Self {
        Self(b[0] as u32 | (b[1] as u32) << 8 | (b[2] as u32) << 16)
    }
    /// Byte `i` (`i < FEATURE_BYTES`) of the bitmap.
    #[must_use]
    pub const fn byte(self, i: usize) -> u8 {
        (self.0 >> (i * 8)) as u8
    }
}

/// Where the feature section's arrays are, relative to the table.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FeatureSection {
    /// The section's offset in the table.
    pub at: u32,
    /// `num_elements`: bytes in each of the three bitmaps.
    pub num_elements: u16,
}

impl FeatureSection {
    /// `features_supported[i]`.
    #[must_use]
    pub const fn supported(&self, i: usize) -> u32 {
        self.at + 6 + i as u32
    }
    /// `features_requested_by_host[i]`.
    #[must_use]
    pub const fn requested(&self, i: usize) -> u32 {
        self.at + 6 + self.num_elements as u32 + i as u32
    }
    /// `features_enabled[i]`.
    #[must_use]
    pub const fn enabled(&self, i: usize) -> u32 {
        self.at + 6 + 2 * self.num_elements as u32 + i as u32
    }
    /// `host_max_known_feature` (after `firmware_max_known_feature`).
    #[must_use]
    pub const fn host_max_known(&self) -> u32 {
        self.at + 6 + 3 * self.num_elements as u32 + 2
    }
    /// Bitmap bytes this driver touches: `num_elements`, at most
    /// [`FEATURE_BYTES`].
    #[must_use]
    pub const fn bytes(&self) -> usize {
        if (self.num_elements as usize) < FEATURE_BYTES {
            self.num_elements as usize
        } else {
            FEATURE_BYTES
        }
    }
    /// Does the section, through `host_max_known_feature`, fit in a table
    /// of `len` bytes?
    #[must_use]
    pub const fn fits(&self, len: u32) -> bool {
        self.host_max_known() as u64 + 2 <= len as u64
    }
}

/// What `pqi_process_config_table()` finds.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct ConfigTable {
    /// The heartbeat counter's offset in the table.
    pub heartbeat: Option<u32>,
    /// The soft reset status byte's offset in the table.
    pub soft_reset: Option<u32>,
    /// The firmware feature section.
    pub features: Option<FeatureSection>,
    /// Sections visited.
    pub sections: u32,
}

impl ConfigTable {
    /// Walk the table in `t` (its bytes from offset 0, `t.len()` its
    /// length).
    #[must_use]
    pub fn walk<B: ByteSource + ?Sized>(t: &B) -> Self {
        let mut out = Self::default();
        if t.len() < 12 {
            return out;
        }
        let mut off = u64::from(t.u32_at(8));
        while let Some(next) = out.visit(t, off) {
            off = next;
        }
        out
    }

    /// Take in the section at `off` and return the offset of the next one.
    /// `None` is the end: no section, no room for one, or enough of them.
    pub(crate) fn visit<B: ByteSource + ?Sized>(&mut self, t: &B, off: u64) -> Option<u64> {
        let len = t.len() as u64;
        if off == 0 || self.sections >= MAX_SECTIONS || off + 4 > len {
            return None;
        }
        let o = off as usize;
        let id = t.u16_at(o);
        let next = t.u16_at(o + 2);
        self.sections += 1;
        match id {
            SECTION_FIRMWARE_FEATURES if off + 6 <= len => {
                self.features = Some(FeatureSection {
                    at: off as u32,
                    num_elements: t.u16_at(o + 4),
                });
            }
            SECTION_HEARTBEAT if off + 8 <= len => self.heartbeat = Some(off as u32 + 4),
            SECTION_SOFT_RESET if off + 5 <= len => self.soft_reset = Some(off as u32 + 4),
            _ => {}
        }
        Some(u64::from(next))
    }
}

/// `pqi_request_firmware_feature()` over the first [`FEATURE_BYTES`]
/// bytes: the requested bitmap is what it held, plus every feature both
/// the firmware supports and Linux knows.
#[must_use]
pub const fn requested(held: Features, supported: Features) -> Features {
    Features(held.0 | (supported.0 & Features::LINUX.0))
}

#[cfg(test)]
#[allow(clippy::many_single_char_names)]
mod tests {
    use super::*;
    use proptest::prelude::*;
    use std::vec::Vec;

    fn table(sections: &[(u16, &[u8])]) -> Vec<u8> {
        let mut t = Vec::from(PQI_CONFIG_TABLE_SIGNATURE);
        t.extend_from_slice(&12u32.to_le_bytes());
        let mut at = 12;
        for (i, (id, body)) in sections.iter().enumerate() {
            let next = if i + 1 == sections.len() {
                0
            } else {
                at + 4 + body.len()
            };
            t.extend_from_slice(&id.to_le_bytes());
            t.extend_from_slice(&(next as u16).to_le_bytes());
            t.extend_from_slice(body);
            at += 4 + body.len();
        }
        t
    }

    #[test]
    fn walk_finds_sections() {
        let feat = [3u8, 0, 0x07, 0x60, 0x06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
        let t = table(&[
            (SECTION_GENERAL_INFO, &[0; 16]),
            (SECTION_FIRMWARE_FEATURES, &feat),
            (SECTION_HEARTBEAT, &[1, 0, 0, 0]),
            (SECTION_SOFT_RESET, &[0, 0, 0, 0]),
        ]);
        let c = ConfigTable::walk(&t[..]);
        assert_eq!(c.sections, 4);
        let f = c.features.unwrap();
        assert_eq!(f.num_elements, 3);
        assert_eq!(f.at, 32);
        assert_eq!(c.heartbeat, Some(32 + 4 + 16 + 4));
        assert_eq!(t[f.supported(0) as usize], 0x07);
        assert_eq!(f.requested(0), f.at + 9);
        assert_eq!(f.host_max_known(), f.at + 6 + 9 + 2);
        assert!(f.fits(t.len() as u32));
        let s = Features::from_bytes([0x07, 0x60, 0x06]);
        assert!(s.contains(Features::MAX_KNOWN_FEATURE));
        assert!(s.contains(Features::TMF_IU_TIMEOUT));
        assert!(s.contains(Features::FW_TRIAGE) && s.contains(Features::RPL_EXTENDED_FORMAT_4_5));
        // UNIQUE_SATA_WWN is never requested.
        let r = requested(
            Features::NONE,
            Features::UNIQUE_SATA_WWN.with(Features::OFA),
        );
        assert_eq!(r, Features::OFA);
    }

    #[test]
    fn walk_survives_a_cycle() {
        let mut t = table(&[(SECTION_DEBUG, &[0; 4])]);
        // Point the only section back at itself.
        t[14..16].copy_from_slice(&12u16.to_le_bytes());
        let c = ConfigTable::walk(&t[..]);
        assert_eq!(c.sections, MAX_SECTIONS);
    }

    proptest! {
        /// Any bytes: the walk ends, and every offset it reports is inside
        /// the table.
        #[test]
        fn walk_is_bounded(t in proptest::collection::vec(any::<u8>(), 0..256)) {
            let c = ConfigTable::walk(&t[..]);
            prop_assert!(c.sections <= MAX_SECTIONS);
            if let Some(h) = c.heartbeat { prop_assert!(h as usize + 4 <= t.len()); }
            if let Some(s) = c.soft_reset { prop_assert!((s as usize) < t.len()); }
            if let Some(f) = c.features { prop_assert!(f.at as usize + 6 <= t.len()); }
        }
    }
}
