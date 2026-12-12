//! PHY configuration commands (Linux `ice_adminq_cmd.h`
//! `struct ice_aqc_get_phy_caps*`, `struct ice_aqc_set_phy_cfg*`,
//! `struct ice_aqc_restart_an`, the `ICE_PHY_TYPE_*` bits; `ice_common.c`
//! `ice_aq_get_phy_caps()`, `ice_aq_set_phy_cfg()`,
//! `ice_copy_phy_caps_to_cfg()`, `ice_phy_caps_equals_cfg()`,
//! `ice_cfg_phy_fec()`, `ice_cfg_phy_fc()`, `ice_caps_to_fec_mode()`,
//! `ice_caps_to_fc_mode()`, `ice_get_link_speed_based_on_phy_type()`,
//! `ice_update_phy_type()`, `ice_aq_set_link_restart_an()`).
//!
//! Firmware reports what the port can do (Get PHY Capabilities, in one of
//! four report modes) and takes a configuration (Set PHY Configuration):
//! the PHY types to advertise, pause and FEC abilities, and whether the
//! link is enabled. The driver builds the configuration from the
//! capabilities and the user's request; everything here is the pure
//! arithmetic of that.

use hw::ByteSource;

use crate::wire::aq::opc;
use libie::Desc;

/// Bytes of `struct ice_aqc_get_phy_caps_data` (with the 16 qualified
/// module entries).
pub const CAPS_SIZE: usize = 48 + 16 * 32;
/// Bytes of `struct ice_aqc_set_phy_cfg_data`.
pub const CFG_SIZE: usize = 24;

/// `ICE_AQC_REPORT_*`: which capabilities Get PHY Capabilities reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportMode {
    /// `ICE_AQC_REPORT_TOPO_CAP_NO_MEDIA`: what the NVM allows.
    TopoNoMedia,
    /// `ICE_AQC_REPORT_TOPO_CAP_MEDIA`: what the plugged media allows.
    TopoMedia,
    /// `ICE_AQC_REPORT_ACTIVE_CFG`: the configuration in force.
    ActiveCfg,
    /// `ICE_AQC_REPORT_DFLT_CFG`: firmware's default configuration (API 1.7.3+).
    DefaultCfg,
}

impl ReportMode {
    /// The `param0` bits.
    #[must_use]
    pub const fn bits(self) -> u16 {
        match self {
            Self::TopoNoMedia => 0,
            Self::TopoMedia => 1 << 1,
            Self::ActiveCfg => 1 << 2,
            Self::DefaultCfg => 1 << 3,
        }
    }
    /// From `param0` (`ICE_AQC_REPORT_MODE_M`); `None` for an undefined mode.
    #[must_use]
    pub const fn from_bits(param0: u16) -> Option<Self> {
        match param0 & REPORT_MODE_M {
            0 => Some(Self::TopoNoMedia),
            0x2 => Some(Self::TopoMedia),
            0x4 => Some(Self::ActiveCfg),
            0x8 => Some(Self::DefaultCfg),
            _ => None,
        }
    }
}

/// `ICE_AQC_REPORT_MODE_M`.
pub const REPORT_MODE_M: u16 = 7 << 1;

/// `caps` bits of Get PHY Capabilities (`ICE_AQC_PHY_*`).
pub mod caps {
    /// `ICE_AQC_PHY_EN_TX_LINK_PAUSE`.
    pub const TX_PAUSE: u8 = 1 << 0;
    /// `ICE_AQC_PHY_EN_RX_LINK_PAUSE`.
    pub const RX_PAUSE: u8 = 1 << 1;
    /// `ICE_AQC_PHY_LOW_POWER_MODE`.
    pub const LOW_POWER: u8 = 1 << 2;
    /// `ICE_AQC_PHY_EN_LINK`.
    pub const EN_LINK: u8 = 1 << 3;
    /// `ICE_AQC_PHY_AN_MODE`.
    pub const AN_MODE: u8 = 1 << 4;
    /// `ICE_AQC_GET_PHY_EN_MOD_QUAL`.
    pub const EN_MOD_QUAL: u8 = 1 << 5;
    /// `ICE_AQC_PHY_EN_AUTO_FEC`.
    pub const AUTO_FEC: u8 = 1 << 7;
    /// `ICE_AQC_PHY_CAPS_MASK`.
    pub const MASK: u8 = 0xFF;
}

/// `caps` bits of Set PHY Configuration (`ICE_AQ_PHY_ENA_*`).
pub mod ena {
    /// `ICE_AQ_PHY_ENA_TX_PAUSE_ABILITY`.
    pub const TX_PAUSE: u8 = 1 << 0;
    /// `ICE_AQ_PHY_ENA_RX_PAUSE_ABILITY`.
    pub const RX_PAUSE: u8 = 1 << 1;
    /// `ICE_AQ_PHY_ENA_LOW_POWER`.
    pub const LOW_POWER: u8 = 1 << 2;
    /// `ICE_AQ_PHY_ENA_LINK`.
    pub const LINK: u8 = 1 << 3;
    /// `ICE_AQ_PHY_ENA_AUTO_LINK_UPDT`: apply at once (restart the link).
    pub const AUTO_LINK_UPDT: u8 = 1 << 5;
    /// `ICE_AQ_PHY_ENA_LESM`.
    pub const LESM: u8 = 1 << 6;
    /// `ICE_AQ_PHY_ENA_AUTO_FEC`.
    pub const AUTO_FEC: u8 = 1 << 7;
    /// `ICE_AQ_PHY_ENA_VALID_MASK`.
    pub const VALID_MASK: u8 = 0xEF;
}

/// `link_fec_options` bits (`ICE_AQC_PHY_FEC_*`).
pub mod fec {
    /// `ICE_AQC_PHY_FEC_10G_KR_40G_KR4_EN`.
    pub const KR_40G_KR4_EN: u8 = 1 << 0;
    /// `ICE_AQC_PHY_FEC_10G_KR_40G_KR4_REQ`.
    pub const KR_40G_KR4_REQ: u8 = 1 << 1;
    /// `ICE_AQC_PHY_FEC_25G_RS_528_REQ`.
    pub const RS_528_REQ: u8 = 1 << 2;
    /// `ICE_AQC_PHY_FEC_25G_KR_REQ`.
    pub const KR_REQ: u8 = 1 << 3;
    /// `ICE_AQC_PHY_FEC_25G_RS_544_REQ`.
    pub const RS_544_REQ: u8 = 1 << 4;
    /// `ICE_AQC_PHY_FEC_25G_RS_CLAUSE91_EN`.
    pub const RS_CLAUSE91_EN: u8 = 1 << 6;
    /// `ICE_AQC_PHY_FEC_25G_KR_CLAUSE74_EN`.
    pub const KR_CLAUSE74_EN: u8 = 1 << 7;
    /// `ICE_AQC_PHY_FEC_MASK`.
    pub const MASK: u8 = 0xDF;
}

/// `ICE_AQC_MOD_ENFORCE_STRICT_MODE`.
pub const MOD_ENFORCE_STRICT: u8 = 1 << 0;
/// `ICE_AQ_LINK_TOPO_UNSUPP_MEDIA` (link status `topo_media_conflict`).
pub const TOPO_UNSUPP_MEDIA: u8 = 1 << 7;
/// `ICE_AQ_LINK_SPEED_M`: every speed.
pub const SPEED_ALL: u16 = 0x0FFF;
/// `ICE_AQ_LINK_SPEED_UNKNOWN`.
pub const SPEED_UNKNOWN: u16 = 1 << 15;
/// `ICE_AQC_RESTART_AN_LINK_RESTART`.
pub const RESTART_AN_LINK_RESTART: u8 = 1 << 1;
/// `ICE_AQC_RESTART_AN_LINK_ENABLE`.
pub const RESTART_AN_LINK_ENABLE: u8 = 1 << 2;

/// `enum ice_fec_mode`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FecMode {
    /// `ICE_FEC_NONE`.
    None,
    /// `ICE_FEC_RS`: Reed-Solomon (clause 91).
    Rs,
    /// `ICE_FEC_BASER`: BASE-R (clause 74).
    BaseR,
    /// `ICE_FEC_AUTO`.
    Auto,
}

/// `enum ice_fc_mode` (the link-level modes).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FcMode {
    /// `ICE_FC_NONE`.
    None,
    /// `ICE_FC_RX_PAUSE`.
    RxPause,
    /// `ICE_FC_TX_PAUSE`.
    TxPause,
    /// `ICE_FC_FULL`.
    Full,
}

/// `struct ice_aqc_get_phy_caps_data` up to the module type (the
/// qualified module list is not read).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyCaps {
    /// `ICE_PHY_TYPE_LOW_*`.
    pub phy_type_low: u64,
    /// `ICE_PHY_TYPE_HIGH_*`.
    pub phy_type_high: u64,
    /// `ICE_AQC_PHY_*` ([`caps`]).
    pub caps: u8,
    /// `low_power_ctrl_an`.
    pub low_power_ctrl_an: u8,
    /// `eee_cap`.
    pub eee_cap: u16,
    /// `eeer_value`.
    pub eeer_value: u16,
    /// `link_fec_options` ([`fec`]).
    pub link_fec_options: u8,
    /// `module_compliance_enforcement`.
    pub module_compliance_enforcement: u8,
    /// `extended_compliance_code`.
    pub extended_compliance_code: u8,
    /// `module_type[3]`.
    pub module_type: [u8; 3],
}

impl PhyCaps {
    /// Decode a response (short responses read as zeros).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        Self {
            phy_type_low: s.u64_at(0),
            phy_type_high: s.u64_at(8),
            caps: s.u8_at(16),
            low_power_ctrl_an: s.u8_at(17),
            eee_cap: s.u16_at(18),
            eeer_value: s.u16_at(20),
            link_fec_options: s.u8_at(34),
            module_compliance_enforcement: s.u8_at(35),
            extended_compliance_code: s.u8_at(36),
            module_type: [s.u8_at(37), s.u8_at(38), s.u8_at(39)],
        }
    }
    /// The first 48 bytes (models; the qualified module list is zero).
    #[must_use]
    pub fn encode(&self) -> [u8; 48] {
        let mut b = [0u8; 48];
        b[0..8].copy_from_slice(&self.phy_type_low.to_le_bytes());
        b[8..16].copy_from_slice(&self.phy_type_high.to_le_bytes());
        b[16] = self.caps;
        b[17] = self.low_power_ctrl_an;
        b[18..20].copy_from_slice(&self.eee_cap.to_le_bytes());
        b[20..22].copy_from_slice(&self.eeer_value.to_le_bytes());
        b[34] = self.link_fec_options;
        b[35] = self.module_compliance_enforcement;
        b[36] = self.extended_compliance_code;
        b[37..40].copy_from_slice(&self.module_type);
        b
    }
    /// `ice_caps_to_fec_mode()`.
    #[must_use]
    pub const fn fec_mode(&self) -> FecMode {
        if self.caps & caps::AUTO_FEC != 0 {
            return FecMode::Auto;
        }
        let o = self.link_fec_options;
        if o & (fec::KR_40G_KR4_EN | fec::KR_40G_KR4_REQ | fec::KR_CLAUSE74_EN | fec::KR_REQ) != 0 {
            return FecMode::BaseR;
        }
        if o & (fec::RS_528_REQ | fec::RS_544_REQ | fec::RS_CLAUSE91_EN) != 0 {
            return FecMode::Rs;
        }
        FecMode::None
    }
    /// `ice_caps_to_fc_mode()`.
    #[must_use]
    pub const fn fc_mode(&self) -> FcMode {
        let tx = self.caps & caps::TX_PAUSE != 0;
        let rx = self.caps & caps::RX_PAUSE != 0;
        match (tx, rx) {
            (true, true) => FcMode::Full,
            (true, false) => FcMode::TxPause,
            (false, true) => FcMode::RxPause,
            (false, false) => FcMode::None,
        }
    }
    /// `ice_copy_phy_caps_to_cfg()`.
    #[must_use]
    pub const fn to_cfg(&self) -> PhyCfg {
        PhyCfg {
            phy_type_low: self.phy_type_low,
            phy_type_high: self.phy_type_high,
            caps: self.caps,
            low_power_ctrl_an: self.low_power_ctrl_an,
            eee_cap: self.eee_cap,
            eeer_value: self.eeer_value,
            link_fec_opt: self.link_fec_options,
            module_compliance_enforcement: self.module_compliance_enforcement,
        }
    }
    /// `ice_phy_caps_equals_cfg()`: the bits common to both, ignoring
    /// the capability-only (`AN_MODE`, `EN_MOD_QUAL`) and
    /// configuration-only (`AUTO_LINK_UPDT`) ones.
    #[must_use]
    pub const fn equals_cfg(&self, cfg: &PhyCfg) -> bool {
        let caps_mask = caps::MASK & !(caps::AN_MODE | caps::EN_MOD_QUAL);
        let cfg_mask = ena::VALID_MASK & !ena::AUTO_LINK_UPDT;
        self.phy_type_low == cfg.phy_type_low
            && self.phy_type_high == cfg.phy_type_high
            && self.caps & caps_mask == cfg.caps & cfg_mask
            && self.low_power_ctrl_an == cfg.low_power_ctrl_an
            && self.eee_cap == cfg.eee_cap
            && self.eeer_value == cfg.eeer_value
            && self.link_fec_options == cfg.link_fec_opt
    }
    /// `caps & ICE_AQC_PHY_EN_LINK`.
    #[must_use]
    pub const fn link_enabled(&self) -> bool {
        self.caps & caps::EN_LINK != 0
    }
}

/// `struct ice_aqc_set_phy_cfg_data`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyCfg {
    /// PHY types to advertise (low).
    pub phy_type_low: u64,
    /// PHY types to advertise (high).
    pub phy_type_high: u64,
    /// `ICE_AQ_PHY_ENA_*` ([`ena`]).
    pub caps: u8,
    /// `low_power_ctrl_an`.
    pub low_power_ctrl_an: u8,
    /// `eee_cap`.
    pub eee_cap: u16,
    /// `eeer_value`.
    pub eeer_value: u16,
    /// `link_fec_opt` ([`fec`]).
    pub link_fec_opt: u8,
    /// `module_compliance_enforcement`.
    pub module_compliance_enforcement: u8,
}

impl PhyCfg {
    /// The 24 wire bytes, `caps` masked to the valid bits as
    /// `ice_aq_set_phy_cfg()` does.
    #[must_use]
    pub fn encode(&self) -> [u8; CFG_SIZE] {
        let mut b = [0u8; CFG_SIZE];
        b[0..8].copy_from_slice(&self.phy_type_low.to_le_bytes());
        b[8..16].copy_from_slice(&self.phy_type_high.to_le_bytes());
        b[16] = self.caps & ena::VALID_MASK;
        b[17] = self.low_power_ctrl_an;
        b[18..20].copy_from_slice(&self.eee_cap.to_le_bytes());
        b[20..22].copy_from_slice(&self.eeer_value.to_le_bytes());
        b[22] = self.link_fec_opt;
        b[23] = self.module_compliance_enforcement;
        b
    }
    /// Decode (models).
    #[must_use]
    pub fn read<S: ByteSource + ?Sized>(s: &S) -> Self {
        Self {
            phy_type_low: s.u64_at(0),
            phy_type_high: s.u64_at(8),
            caps: s.u8_at(16),
            low_power_ctrl_an: s.u8_at(17),
            eee_cap: s.u16_at(18),
            eeer_value: s.u16_at(20),
            link_fec_opt: s.u8_at(22),
            module_compliance_enforcement: s.u8_at(23),
        }
    }
    /// `ice_cfg_phy_fec()` given the baseline capabilities firmware
    /// reported (`base`): take its auto-FEC bit and FEC options, then
    /// narrow them to the mode.
    #[must_use]
    pub const fn with_fec(mut self, base: &PhyCaps, mode: FecMode) -> Self {
        self.caps |= base.caps & caps::AUTO_FEC;
        self.link_fec_opt = base.link_fec_options;
        match mode {
            FecMode::BaseR => {
                self.link_fec_opt &= fec::KR_40G_KR4_EN | fec::KR_CLAUSE74_EN;
                self.link_fec_opt |= fec::KR_40G_KR4_REQ | fec::KR_REQ;
            }
            FecMode::Rs => {
                self.link_fec_opt &= fec::RS_CLAUSE91_EN;
                self.link_fec_opt |= fec::RS_528_REQ | fec::RS_544_REQ;
            }
            FecMode::None => self.link_fec_opt &= !fec::MASK,
            FecMode::Auto => {
                self.caps &= caps::MASK;
                self.link_fec_opt |= base.link_fec_options;
            }
        }
        self
    }
    /// `ice_cfg_phy_fc()`: replace the pause abilities.
    #[must_use]
    pub const fn with_fc(mut self, mode: FcMode) -> Self {
        let pause = match mode {
            FcMode::Full => ena::TX_PAUSE | ena::RX_PAUSE,
            FcMode::RxPause => ena::RX_PAUSE,
            FcMode::TxPause => ena::TX_PAUSE,
            FcMode::None => 0,
        };
        self.caps = (self.caps & !(ena::TX_PAUSE | ena::RX_PAUSE)) | pause;
        self
    }
    /// `caps & ICE_AQ_PHY_ENA_LINK`.
    #[must_use]
    pub const fn link_enabled(&self) -> bool {
        self.caps & ena::LINK != 0
    }
}

/// The user's link request (`phy->curr_user_*_req`) and how
/// `ice_phy_cfg()` turns it, with the capabilities, into a configuration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkRequest {
    /// `ICE_AQ_LINK_SPEED_*` bits to allow (`curr_user_speed_req`).
    pub speeds: u16,
    /// FEC mode (`curr_user_fec_req`).
    pub fec: FecMode,
    /// Flow control (`curr_user_fc_req`).
    pub fc: FcMode,
}

/// `ice_phy_cfg()` from the baseline capabilities (`base`, default or
/// topology report): copy them, keep the PHY types of the requested speeds
/// (or all of them when none match), apply FEC from the capabilities
/// `ice_cfg_phy_fec()` reads again (`fec_base`; the same report), falling
/// back to `base`'s options when the result is not a subset, and flow
/// control; enable automatic link update and set or clear the link.
#[must_use]
pub const fn build_cfg(
    base: &PhyCaps,
    fec_base: &PhyCaps,
    req: &LinkRequest,
    link_en: bool,
) -> PhyCfg {
    let mut cfg = base.to_cfg();
    let (lo, hi) = phy_types_for_speeds(req.speeds);
    cfg.phy_type_low = base.phy_type_low & lo;
    cfg.phy_type_high = base.phy_type_high & hi;
    if cfg.phy_type_low == 0 && cfg.phy_type_high == 0 {
        cfg.phy_type_low = base.phy_type_low;
        cfg.phy_type_high = base.phy_type_high;
    }
    cfg = cfg.with_fec(fec_base, req.fec);
    if cfg.link_fec_opt != cfg.link_fec_opt & base.link_fec_options {
        cfg.caps |= base.caps & caps::AUTO_FEC;
        cfg.link_fec_opt = base.link_fec_options;
    }
    cfg = cfg.with_fc(req.fc);
    cfg.caps |= ena::AUTO_LINK_UPDT;
    if link_en {
        cfg.caps |= ena::LINK;
    } else {
        cfg.caps &= !ena::LINK;
    }
    cfg
}

/// `ICE_AQ_LINK_SPEED_*` of each `phy_type_low` bit
/// (`ice_get_link_speed_based_on_phy_type()`).
const LOW_SPEED: [u16; 64] = {
    let mut t = [0u16; 64];
    let mut i = 0;
    while i < 64 {
        t[i] = match i {
            0 | 1 => 1 << 1,   // 100M
            2..=6 => 1 << 2,   // 1G
            7..=9 => 1 << 3,   // 2.5G
            10 | 11 => 1 << 4, // 5G
            12..=18 => 1 << 5, // 10G
            19..=29 => 1 << 7, // 25G
            30..=35 => 1 << 8, // 40G
            36..=50 => 1 << 9, // 50G
            _ => 1 << 10,      // 100G (51..=63)
        };
        i += 1;
    }
    t
};

/// The speed of a single PHY type (`ice_get_link_speed_based_on_phy_type()`):
/// [`SPEED_UNKNOWN`] unless exactly one of the two words names a known type.
#[must_use]
pub const fn speed_of_phy_type(low: u64, high: u64) -> u16 {
    let l = if low.is_power_of_two() {
        LOW_SPEED[low.trailing_zeros() as usize]
    } else {
        SPEED_UNKNOWN
    };
    let h = if high.is_power_of_two() {
        match high.trailing_zeros() {
            0..=4 => 1 << 10,  // 100G
            5..=12 => 1 << 11, // 200G
            _ => SPEED_UNKNOWN,
        }
    } else {
        SPEED_UNKNOWN
    };
    match (l == SPEED_UNKNOWN, h == SPEED_UNKNOWN) {
        (true, true) | (false, false) => SPEED_UNKNOWN,
        (false, true) => l,
        (true, false) => h,
    }
}

/// `ICE_PHY_TYPE_HIGH_MAX_INDEX`.
pub const PHY_TYPE_HIGH_MAX_INDEX: u32 = 12;

/// `ice_update_phy_type()`: every PHY type whose speed is in `speeds`.
#[must_use]
pub const fn phy_types_for_speeds(speeds: u16) -> (u64, u64) {
    let mut lo = 0u64;
    let mut hi = 0u64;
    let mut i = 0u32;
    while i < 64 {
        if speeds & speed_of_phy_type(1 << i, 0) != 0 {
            lo |= 1 << i;
        }
        i += 1;
    }
    let mut i = 0u32;
    while i <= PHY_TYPE_HIGH_MAX_INDEX {
        if speeds & speed_of_phy_type(0, 1 << i) != 0 {
            hi |= 1 << i;
        }
        i += 1;
    }
    (lo, hi)
}

/// The Get PHY Capabilities (`0x0600`) command (`ice_aq_get_phy_caps()`
/// without qualified modules).
#[must_use]
pub const fn get_phy_caps(lport: u8, mode: ReportMode) -> Desc {
    Desc::direct(opc::GET_PHY_CAPS)
        .with_p8(0, lport)
        .with_p16(2, mode.bits())
}

/// The Set PHY Configuration (`0x0601`) command.
#[must_use]
pub const fn set_phy_cfg(lport: u8) -> Desc {
    Desc::direct(opc::SET_PHY_CFG)
        .with_p8(0, lport)
        .reads_buffer()
}

/// The Restart Autonegotiation (`0x0605`) command
/// (`ice_aq_set_link_restart_an()`, reference clock unchanged).
#[must_use]
pub const fn restart_an(lport: u8, ena_link: bool) -> Desc {
    let flags = RESTART_AN_LINK_RESTART | if ena_link { RESTART_AN_LINK_ENABLE } else { 0 };
    Desc::direct(opc::RESTART_AN)
        .with_p8(0, lport)
        .with_p8(2, flags)
}

/// `ice_is_fw_api_min_ver()`.
#[must_use]
pub const fn api_at_least(have: (u8, u8, u8), want: (u8, u8, u8)) -> bool {
    if have.0 == want.0 {
        have.1 > want.1 || (have.1 == want.1 && have.2 >= want.2)
    } else {
        have.0 > want.0
    }
}

/// `ICE_FW_API_REPORT_DFLT_CFG_*`: firmware reports its default configuration.
pub const API_REPORT_DFLT_CFG: (u8, u8, u8) = (1, 7, 3);
/// `ICE_FW_API_LINK_OVERRIDE_*`: firmware supports link default override.
pub const API_LINK_OVERRIDE: (u8, u8, u8) = (1, 5, 2);

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn speeds_follow_linux_table() {
        assert_eq!(speed_of_phy_type(1 << 0, 0), 1 << 1);
        assert_eq!(speed_of_phy_type(1 << 13, 0), 1 << 5); // 10G SFI DA
        assert_eq!(speed_of_phy_type(1 << 22, 0), 1 << 7); // 25GBASE-CR1
        assert_eq!(speed_of_phy_type(1 << 63, 0), 1 << 10); // 100GBASE-DR
        assert_eq!(speed_of_phy_type(0, 1 << 4), 1 << 10);
        assert_eq!(speed_of_phy_type(0, 1 << 12), 1 << 11);
        assert_eq!(speed_of_phy_type(0, 1 << 13), SPEED_UNKNOWN);
        assert_eq!(speed_of_phy_type(3, 0), SPEED_UNKNOWN);
        assert_eq!(speed_of_phy_type(1, 1), SPEED_UNKNOWN);
        assert_eq!(phy_types_for_speeds(SPEED_ALL), (u64::MAX, 0x1FFF));
        assert_eq!(phy_types_for_speeds(1 << 7), (0x3FF8_0000, 0));
    }

    #[test]
    fn report_modes_roundtrip() {
        for m in [
            ReportMode::TopoNoMedia,
            ReportMode::TopoMedia,
            ReportMode::ActiveCfg,
            ReportMode::DefaultCfg,
        ] {
            assert_eq!(ReportMode::from_bits(m.bits()), Some(m));
        }
        assert_eq!(ReportMode::from_bits(0x6), None);
    }

    #[test]
    fn restart_an_layout() {
        let d = restart_an(1, true);
        assert_eq!((d.p8(0), d.p8(2)), (1, 0x6));
        assert_eq!(restart_an(0, false).p8(2), 0x2);
    }

    #[test]
    fn api_minimums() {
        assert!(api_at_least((1, 7, 3), API_REPORT_DFLT_CFG));
        assert!(!api_at_least((1, 7, 2), API_REPORT_DFLT_CFG));
        assert!(api_at_least((1, 8, 0), API_REPORT_DFLT_CFG));
        assert!(api_at_least((2, 0, 0), API_REPORT_DFLT_CFG));
        assert!(!api_at_least((1, 5, 0), API_LINK_OVERRIDE));
    }

    fn arb_caps() -> impl Strategy<Value = PhyCaps> {
        (
            any::<u64>(),
            any::<u64>(),
            any::<[u8; 2]>(),
            any::<u16>(),
            any::<u16>(),
            any::<[u8; 6]>(),
        )
            .prop_map(|(lo, hi, c, eee, eeer, b)| PhyCaps {
                phy_type_low: lo,
                phy_type_high: hi,
                caps: c[0],
                low_power_ctrl_an: c[1],
                eee_cap: eee,
                eeer_value: eeer,
                link_fec_options: b[0],
                module_compliance_enforcement: b[1],
                extended_compliance_code: b[2],
                module_type: [b[3], b[4], b[5]],
            })
    }

    proptest! {
        #[test]
        fn caps_roundtrip(c in arb_caps()) {
            prop_assert_eq!(PhyCaps::read(&c.encode()[..]), c);
        }

        #[test]
        fn cfg_roundtrips_masked(c in arb_caps()) {
            let cfg = c.to_cfg();
            let back = PhyCfg::read(&cfg.encode()[..]);
            prop_assert_eq!(back, PhyCfg { caps: cfg.caps & ena::VALID_MASK, ..cfg });
        }

        #[test]
        fn a_copy_equals_its_caps(c in arb_caps()) {
            // bit 4 and 5 of caps are not part of the comparison; bit 4 is
            // masked by VALID_MASK on the cfg side as well
            prop_assert!(c.equals_cfg(&c.to_cfg()));
        }

        #[test]
        fn fc_touches_only_pause(c in arb_caps(), m in 0u8..4) {
            let mode = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][usize::from(m)];
            let cfg = c.to_cfg().with_fc(mode);
            prop_assert_eq!(cfg.caps & !3, c.caps & !3);
            let back = PhyCaps { caps: cfg.caps, ..c };
            prop_assert_eq!(back.fc_mode(), mode);
        }

        #[test]
        fn built_cfg_is_within_caps(c in arb_caps(), speeds in any::<u16>(), link_en: bool, f in 0u8..4, fc in 0u8..4) {
            let req = LinkRequest {
                speeds,
                fec: [FecMode::None, FecMode::Rs, FecMode::BaseR, FecMode::Auto][usize::from(f)],
                fc: [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][usize::from(fc)],
            };
            let cfg = build_cfg(&c, &c, &req, link_en);
            prop_assert_eq!(cfg.phy_type_low & !c.phy_type_low, 0);
            prop_assert_eq!(cfg.phy_type_high & !c.phy_type_high, 0);
            prop_assert_eq!(cfg.link_enabled(), link_en);
            prop_assert!(cfg.caps & ena::AUTO_LINK_UPDT != 0);
            prop_assert_eq!(PhyCaps { caps: cfg.caps, ..c }.fc_mode(), req.fc);
        }
    }
}
