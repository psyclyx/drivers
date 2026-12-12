//! SFP+ module classification: Linux's reading of the SFF-8472
//! identification bytes ([`sff::Id`]) on 82599 and later (`ixgbe_phy.c`
//! `ixgbe_identify_sfp_module_generic()`,
//! `ixgbe_get_sfp_init_sequence_offsets()`; `ixgbe_82599.c`
//! `ixgbe_get_link_capabilities_82599()`).
//!
//! The SFF-8472 vocabulary (page addresses, field offsets, identifier
//! and compliance codes, the module-info decision) is the `sff` spec
//! crate's, shared with igb. What stays here is ixgbe's: the
//! `ixgbe_sfp_type` numbering the NVM's init lists are keyed on, the
//! vendor qualification list, the `ALLOW_ANY_SFP` policy, and the order
//! in which Linux reads the optional bytes.
//!
//! The classification is pure: [`classify`] takes the bytes (and the
//! port, which picks the `_core0`/`_core1` variant) and returns the
//! module type Linux would record, or why Linux refuses the module. The
//! driver reads the bytes over I2C ([`crate::i2c`]); [`wants_cable_spec`]
//! and [`wants_sm_length`] say which optional bytes Linux reads for a
//! given set of mandatory ones, so the read sequence matches.

use sff::{Id, cable_spec, comp_10g, eth, identifier};

/// `IXGBE_SFF_VENDOR_OUI_TYCO`.
pub const OUI_TYCO: u32 = 0x0040_7600;
/// `IXGBE_SFF_VENDOR_OUI_FTL`.
pub const OUI_FTL: u32 = 0x0090_6500;
/// `IXGBE_SFF_VENDOR_OUI_AVAGO`.
pub const OUI_AVAGO: u32 = 0x0017_6A00;
/// `IXGBE_SFF_VENDOR_OUI_INTEL`.
pub const OUI_INTEL: u32 = 0x001B_2100;

/// The identification bytes of a module page image as ixgbe reads them:
/// the optional bytes only where [`wants_cable_spec`] /
/// [`wants_sm_length`] (zero otherwise), so it equals what the driver
/// records (models, tests).
#[must_use]
pub fn id_as_read(e: &[u8; 256]) -> Id {
    let all = Id::from_page(e);
    let mut s = Id {
        cable_spec: 0,
        sm_length_km: 0,
        sm_length_100m: 0,
        ..all
    };
    if wants_cable_spec(&s) {
        s.cable_spec = all.cable_spec;
    }
    if wants_sm_length(&s) {
        s.sm_length_km = all.sm_length_km;
        s.sm_length_100m = all.sm_length_100m;
    }
    s
}

/// Does Linux read byte 60 (cable specification) for these bytes? Only
/// for an active (and not passive) direct-attach cable.
#[inline]
#[must_use]
pub const fn wants_cable_spec(s: &Id) -> bool {
    !s.is_passive_da() && s.is_active_da()
}

/// Does Linux read bytes 14-15 (single-mode length)? Only for the 10G BX
/// candidate: no 10G codes, 12.5 GBd, no DA cable, and none of the
/// earlier branches matched.
#[inline]
#[must_use]
pub const fn wants_sm_length(s: &Id) -> bool {
    !s.is_passive_da()
        && !s.is_active_da()
        && s.comp_10g & (comp_10g::BASE_SR | comp_10g::BASE_LR) == 0
        && s.comp_1g & (eth::BASE_T_1000 | eth::BASE_SX_1000 | eth::BASE_LX_1000) == 0
        && !(s.comp_1g & eth::BASE_BX10 != 0 && s.bitrate_nominal == 0x0D)
        && s.comp_10g == 0
        && s.bitrate_nominal == 0x67
}

/// The module kinds Linux distinguishes on 82599 and later (`enum
/// ixgbe_sfp_type` without the port suffix).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SfpKind {
    /// Passive direct-attach copper (`da_cu`).
    DaCu,
    /// 10GBASE-SR or -LR optics (`srlr`).
    SrLr,
    /// Active limiting direct-attach (`da_act_lmt`).
    DaActLmt,
    /// 1000BASE-T (`1g_cu`).
    Cu1g,
    /// 1000BASE-SX (`1g_sx`).
    Sx1g,
    /// 1000BASE-LX (`1g_lx`).
    Lx1g,
    /// 1000BASE-BX10 (`1g_bx`).
    Bx1g,
    /// 10G-BX (`10g_bx`).
    Bx10g,
}

impl SfpKind {
    /// The `ixgbe_sfp_type` value for port `lan` (0 or 1): the number the
    /// NVM's PHY init list is keyed on.
    #[inline]
    #[must_use]
    pub const fn sfp_type(self, lan: u8) -> u16 {
        let k = match self {
            Self::DaCu => 0,
            Self::SrLr => 1,
            Self::DaActLmt => 2,
            Self::Cu1g => 3,
            Self::Sx1g => 4,
            Self::Lx1g => 5,
            Self::Bx1g => 6,
            Self::Bx10g => 7,
        };
        3 + 2 * k + (lan as u16 & 1)
    }

    /// The kind whose init sequence this module uses: limiting active
    /// cables, 10G BX and every 1G module are "initialized as SR modules"
    /// (`ixgbe_get_sfp_init_sequence_offsets()`).
    #[inline]
    #[must_use]
    pub const fn init_kind(self) -> Self {
        match self {
            Self::DaCu => Self::DaCu,
            _ => Self::SrLr,
        }
    }

    /// A 1G-only module (`ixgbe_get_link_capabilities_82599()`'s first
    /// test: link is 1 Gb/s with autonegotiation).
    #[inline]
    #[must_use]
    pub const fn is_1g(self) -> bool {
        matches!(self, Self::Cu1g | Self::Sx1g | Self::Lx1g | Self::Bx1g)
    }

    /// One of the kinds Linux accepts without 10G compliance codes and
    /// without `ALLOW_ANY_SFP`.
    const fn always_allowed(self) -> bool {
        matches!(
            self,
            Self::Cu1g | Self::Sx1g | Self::Lx1g | Self::Bx1g | Self::Bx10g
        )
    }
}

/// Who made the module (`ixgbe_phy_sfp_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SfpVendor {
    /// Tyco passive cable (`ixgbe_phy_sfp_passive_tyco`).
    PassiveTyco,
    /// Another passive cable (`ixgbe_phy_sfp_passive_unknown`).
    PassiveUnknown,
    /// Another active cable (`ixgbe_phy_sfp_active_unknown`).
    ActiveUnknown,
    /// Avago (`ixgbe_phy_sfp_avago`).
    Avago,
    /// Finisar optics (`ixgbe_phy_sfp_ftl`).
    Ftl,
    /// Finisar active cable (`ixgbe_phy_sfp_ftl_active`).
    FtlActive,
    /// Intel (`ixgbe_phy_sfp_intel`).
    Intel,
    /// Anyone else (`ixgbe_phy_sfp_unknown`).
    Unknown,
}

/// What Linux concludes about a module.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SfpModule {
    /// The module kind, `None` for `ixgbe_sfp_type_unknown` (an active
    /// cable that is not limiting, or nothing matched).
    pub kind: Option<SfpKind>,
    /// The port, for [`sfp_type`](Self::sfp_type).
    pub lan: u8,
    /// The vendor.
    pub vendor: SfpVendor,
    /// Dual-rate optics (`phy.multispeed_fiber`): 1G SX with 10G SR, or
    /// 1G LX with 10G LR.
    pub multispeed: bool,
    /// The bytes it was classified from.
    pub id: Id,
}

impl SfpModule {
    /// `hw->phy.sfp_type` (`ixgbe_sfp_type_unknown` = `0xFFFF`).
    #[inline]
    #[must_use]
    pub const fn sfp_type(&self) -> u16 {
        match self.kind {
            Some(k) => k.sfp_type(self.lan),
            None => SFP_TYPE_UNKNOWN,
        }
    }
}

/// `ixgbe_sfp_type_unknown`.
pub const SFP_TYPE_UNKNOWN: u16 = 0xFFFF;
/// `ixgbe_sfp_type_not_present`.
pub const SFP_TYPE_NOT_PRESENT: u16 = 0xFFFE;

/// Why Linux refuses a module (`-EOPNOTSUPP`, `ixgbe_phy_sfp_unsupported`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SfpReject {
    /// Not an SFP (`identifier != IXGBE_SFF_IDENTIFIER_SFP`); a QSFP+ is
    /// identified separately.
    NotSfp,
    /// No 10G compliance code and not one of the 1G or BX kinds.
    No10gCodes,
    /// Not an Intel module, the NVM does not allow any module
    /// (`IXGBE_DEVICE_CAPS_ALLOW_ANY_SFP`), and the caller did not ask to
    /// allow unsupported ones (`allow_unsupported_sfp`).
    NotQualified,
}

/// Who may plug in what: `IXGBE_DEVICE_CAPS_ALLOW_ANY_SFP` from the NVM
/// and the `allow_unsupported_sfp` module parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SfpPolicy {
    /// The NVM's device capabilities allow any module.
    pub allow_any: bool,
    /// The caller allows untested modules (Linux warns).
    pub allow_unsupported: bool,
}

/// `ixgbe_identify_sfp_module_generic()` for 82599 and later, from the
/// bytes read: the module, or why it is refused. `lan` is the port
/// (`hw->bus.lan_id`).
pub const fn classify(s: &Id, lan: u8, policy: SfpPolicy) -> Result<SfpModule, SfpReject> {
    if s.identifier != identifier::SFP {
        return Err(SfpReject::NotSfp);
    }
    let kind = if s.is_passive_da() {
        Some(SfpKind::DaCu)
    } else if s.is_active_da() {
        if s.cable_spec & cable_spec::ACTIVE_LIMITING != 0 {
            Some(SfpKind::DaActLmt)
        } else {
            None
        }
    } else if s.comp_10g & (comp_10g::BASE_SR | comp_10g::BASE_LR) != 0 {
        Some(SfpKind::SrLr)
    } else if s.comp_1g & eth::BASE_T_1000 != 0 {
        Some(SfpKind::Cu1g)
    } else if s.comp_1g & eth::BASE_SX_1000 != 0 {
        Some(SfpKind::Sx1g)
    } else if s.comp_1g & eth::BASE_LX_1000 != 0 {
        Some(SfpKind::Lx1g)
    } else if s.comp_1g & eth::BASE_BX10 != 0 && s.bitrate_nominal == 0x0D {
        // "by convention 1.25 Gb/s should be rounded up to 0Dh"
        Some(SfpKind::Bx1g)
    } else if s.comp_10g == 0 && s.bitrate_nominal == 0x67 {
        // "12.5 Gb/s (67h) and Single Mode fibre with at least 1km"
        if s.sm_length_km > 0 || s.sm_length_100m >= 10 {
            Some(SfpKind::Bx10g)
        } else {
            None
        }
    } else {
        None
    };
    let multispeed = (s.comp_1g & eth::BASE_SX_1000 != 0 && s.comp_10g & comp_10g::BASE_SR != 0)
        || (s.comp_1g & eth::BASE_LX_1000 != 0 && s.comp_10g & comp_10g::BASE_LR != 0);
    let vendor = match s.vendor_oui() {
        OUI_TYCO if s.is_passive_da() => SfpVendor::PassiveTyco,
        OUI_FTL if s.is_active_da() => SfpVendor::FtlActive,
        OUI_FTL => SfpVendor::Ftl,
        OUI_AVAGO => SfpVendor::Avago,
        OUI_INTEL => SfpVendor::Intel,
        _ if s.is_passive_da() => SfpVendor::PassiveUnknown,
        _ if s.is_active_da() => SfpVendor::ActiveUnknown,
        // Linux leaves a Tyco OUI on a non-passive module at its previous
        // phy type; the next identification starts from "unknown".
        _ => SfpVendor::Unknown,
    };
    let m = SfpModule {
        kind,
        lan,
        vendor,
        multispeed,
        id: *s,
    };
    // "Allow any DA cable vendor"
    if s.cable_tech & (sff::cable::PASSIVE | sff::cable::ACTIVE) != 0 {
        return Ok(m);
    }
    let allowed = match kind {
        Some(k) => k.always_allowed(),
        None => false,
    };
    // "Verify supported 1G SFP modules"
    if s.comp_10g == 0 && !allowed {
        return Err(SfpReject::No10gCodes);
    }
    if !policy.allow_any && !allowed {
        // "Make sure we're a supported PHY type"
        if matches!(vendor, SfpVendor::Intel) || policy.allow_unsupported {
            return Ok(m);
        }
        return Err(SfpReject::NotQualified);
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    fn sr(oui: u32) -> Id {
        Id {
            identifier: identifier::SFP,
            comp_10g: comp_10g::BASE_SR,
            comp_1g: eth::BASE_SX_1000,
            bitrate_nominal: 0x67,
            oui: [(oui >> 24) as u8, (oui >> 16) as u8, (oui >> 8) as u8],
            ..Id::default()
        }
    }

    #[test]
    fn linux_classification() {
        let p = SfpPolicy::default();
        let m = classify(&sr(OUI_INTEL), 0, p).unwrap();
        assert_eq!(
            (m.kind, m.sfp_type(), m.vendor),
            (Some(SfpKind::SrLr), 5, SfpVendor::Intel)
        );
        assert!(m.multispeed);
        assert_eq!(classify(&sr(OUI_INTEL), 1, p).unwrap().sfp_type(), 6);
        // A third-party SR optic needs ALLOW_ANY_SFP or allow_unsupported.
        assert_eq!(classify(&sr(OUI_AVAGO), 0, p), Err(SfpReject::NotQualified));
        assert!(
            classify(
                &sr(OUI_AVAGO),
                0,
                SfpPolicy {
                    allow_any: true,
                    ..p
                }
            )
            .is_ok()
        );
        assert!(
            classify(
                &sr(OUI_AVAGO),
                0,
                SfpPolicy {
                    allow_unsupported: true,
                    ..p
                }
            )
            .is_ok()
        );
        // Any DA cable is fine.
        let da = Id {
            identifier: 3,
            cable_tech: sff::cable::PASSIVE,
            oui: [0, 0x40, 0x76],
            ..Id::default()
        };
        let m = classify(&da, 1, p).unwrap();
        assert_eq!((m.sfp_type(), m.vendor), (4, SfpVendor::PassiveTyco));
        let act = Id {
            identifier: 3,
            cable_tech: sff::cable::ACTIVE,
            ..Id::default()
        };
        assert!(wants_cable_spec(&act));
        assert_eq!(classify(&act, 0, p).unwrap().sfp_type(), SFP_TYPE_UNKNOWN);
        let lmt = Id {
            cable_spec: cable_spec::ACTIVE_LIMITING,
            ..act
        };
        assert_eq!(classify(&lmt, 0, p).unwrap().sfp_type(), 7);
        // 1G modules are always allowed.
        let sx = Id {
            identifier: 3,
            comp_1g: eth::BASE_SX_1000,
            ..Id::default()
        };
        assert_eq!(classify(&sx, 0, p).unwrap().kind, Some(SfpKind::Sx1g));
        let bx = Id {
            identifier: 3,
            comp_1g: eth::BASE_BX10,
            bitrate_nominal: 0x0D,
            ..Id::default()
        };
        assert_eq!(classify(&bx, 1, p).unwrap().sfp_type(), 16);
        let bx10 = Id {
            identifier: 3,
            bitrate_nominal: 0x67,
            ..Id::default()
        };
        assert!(wants_sm_length(&bx10));
        assert_eq!(classify(&bx10, 0, p), Err(SfpReject::No10gCodes));
        let bx10 = Id {
            sm_length_km: 10,
            ..bx10
        };
        assert_eq!(classify(&bx10, 0, p).unwrap().kind, Some(SfpKind::Bx10g));
        // Nothing at all: refused; a QSFP: not an SFP.
        assert_eq!(
            classify(
                &Id {
                    identifier: 3,
                    ..Id::default()
                },
                0,
                p
            ),
            Err(SfpReject::No10gCodes)
        );
        assert_eq!(
            classify(
                &Id {
                    identifier: 0xD,
                    ..Id::default()
                },
                0,
                p
            ),
            Err(SfpReject::NotSfp)
        );
        assert_eq!(SfpKind::Lx1g.init_kind(), SfpKind::SrLr);
        assert_eq!(SfpKind::DaCu.init_kind(), SfpKind::DaCu);
    }

    proptest! {
        /// The type numbers are Linux's enum: 3..=18, core0 odd, core1 even.
        #[test]
        fn sfp_type_numbers(lan in 0u8..2, k in 0usize..8) {
            let kinds = [SfpKind::DaCu, SfpKind::SrLr, SfpKind::DaActLmt, SfpKind::Cu1g, SfpKind::Sx1g, SfpKind::Lx1g, SfpKind::Bx1g, SfpKind::Bx10g];
            let t = kinds[k].sfp_type(lan);
            prop_assert!((3..=18).contains(&t));
            prop_assert_eq!(t % 2 == 1, lan == 0);
        }

        /// Anything accepted is an SFP, and a DA cable is always accepted.
        #[test]
        fn accepted_modules_are_sfps(b in proptest::array::uniform16(any::<u8>()), lan in 0u8..2, any_: bool, unsup: bool) {
            let s = Id { identifier: b[0], comp_10g: b[1], comp_1g: b[2], cable_tech: b[3], bitrate_nominal: b[4], cable_spec: b[5], sm_length_km: b[6], sm_length_100m: b[7], oui: [b[8], b[9], b[10]] };
            let r = classify(&s, lan, SfpPolicy { allow_any: any_, allow_unsupported: unsup });
            if r.is_ok() { prop_assert_eq!(s.identifier, identifier::SFP); }
            if s.identifier == identifier::SFP && s.cable_tech & (sff::cable::PASSIVE | sff::cable::ACTIVE) != 0 {
                prop_assert!(r.is_ok());
            }
        }
    }
}
