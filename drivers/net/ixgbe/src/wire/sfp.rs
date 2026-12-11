//! SFP+ module identification: the SFF-8472 bytes ixgbe reads from the
//! module EEPROM at I2C address `0xA0`, and Linux's classification of
//! them (`ixgbe_phy.h` `IXGBE_SFF_*`; `ixgbe_phy.c`
//! `ixgbe_identify_sfp_module_generic()`,
//! `ixgbe_get_sfp_init_sequence_offsets()`; `ixgbe_82599.c`
//! `ixgbe_get_link_capabilities_82599()`).
//!
//! The classification is pure: [`classify`] takes the bytes (and the
//! port, which picks the `_core0`/`_core1` variant) and returns the
//! module type Linux would record, or why Linux refuses the module. The
//! driver reads the bytes over I2C ([`crate::i2c`]); [`wants_cable_spec`]
//! and [`wants_sm_length`] say which optional bytes Linux reads for a
//! given set of mandatory ones, so the read sequence matches.
//!
//! SFF-8472 is its own specification; this codec stays here until a
//! second family (igb's SFP ports, i40e) needs it, then it is a `spec`
//! crate's.

/// Byte offsets in the module EEPROM (`IXGBE_SFF_*`).
pub mod byte {
    /// Physical device identifier (`IXGBE_SFF_IDENTIFIER`).
    pub const IDENTIFIER: u8 = 0x00;
    /// 10G Ethernet compliance codes (`IXGBE_SFF_10GBE_COMP_CODES`).
    pub const COMP_CODES_10G: u8 = 0x03;
    /// 1G Ethernet compliance codes (`IXGBE_SFF_1GBE_COMP_CODES`).
    pub const COMP_CODES_1G: u8 = 0x06;
    /// SFP+ cable technology (`IXGBE_SFF_CABLE_TECHNOLOGY`).
    pub const CABLE_TECHNOLOGY: u8 = 0x08;
    /// Nominal bit rate in 100 MBd (`IXGBE_SFF_BITRATE_NOMINAL`).
    pub const BITRATE_NOMINAL: u8 = 0x0C;
    /// Single-mode length in km (`IXGBE_SFF_SM_LENGTH_KM`).
    pub const SM_LENGTH_KM: u8 = 0x0E;
    /// Single-mode length in 100 m (`IXGBE_SFF_SM_LENGTH_100M`).
    pub const SM_LENGTH_100M: u8 = 0x0F;
    /// Vendor OUI, first byte (`IXGBE_SFF_VENDOR_OUI_BYTE0`).
    pub const VENDOR_OUI_BYTE0: u8 = 0x25;
    /// Second byte.
    pub const VENDOR_OUI_BYTE1: u8 = 0x26;
    /// Third byte.
    pub const VENDOR_OUI_BYTE2: u8 = 0x27;
    /// Cable specification compliance (`IXGBE_SFF_CABLE_SPEC_COMP`).
    pub const CABLE_SPEC_COMP: u8 = 0x3C;
}

/// `IXGBE_I2C_EEPROM_DEV_ADDR`: the module's ID EEPROM.
pub const EEPROM_DEV_ADDR: u8 = 0xA0;
/// `IXGBE_I2C_EEPROM_DEV_ADDR2`: the SFF-8472 diagnostics page.
pub const EEPROM_DEV_ADDR2: u8 = 0xA2;
/// `IXGBE_SFF_IDENTIFIER_SFP`.
pub const IDENTIFIER_SFP: u8 = 0x03;
/// `IXGBE_SFF_IDENTIFIER_QSFP_PLUS`.
pub const IDENTIFIER_QSFP_PLUS: u8 = 0x0D;

/// `IXGBE_SFF_DA_PASSIVE_CABLE`.
pub const DA_PASSIVE_CABLE: u8 = 0x04;
/// `IXGBE_SFF_DA_ACTIVE_CABLE`.
pub const DA_ACTIVE_CABLE: u8 = 0x08;
/// `IXGBE_SFF_DA_SPEC_ACTIVE_LIMITING`.
pub const DA_SPEC_ACTIVE_LIMITING: u8 = 0x04;
/// `IXGBE_SFF_1GBASESX_CAPABLE`.
pub const BASESX_1G: u8 = 0x01;
/// `IXGBE_SFF_1GBASELX_CAPABLE`.
pub const BASELX_1G: u8 = 0x02;
/// `IXGBE_SFF_1GBASET_CAPABLE`.
pub const BASET_1G: u8 = 0x08;
/// `IXGBE_SFF_BASEBX10_CAPABLE`.
pub const BASEBX10: u8 = 0x40;
/// `IXGBE_SFF_10GBASESR_CAPABLE`.
pub const BASESR_10G: u8 = 0x10;
/// `IXGBE_SFF_10GBASELR_CAPABLE`.
pub const BASELR_10G: u8 = 0x20;

/// `IXGBE_SFF_VENDOR_OUI_TYCO`.
pub const OUI_TYCO: u32 = 0x0040_7600;
/// `IXGBE_SFF_VENDOR_OUI_FTL`.
pub const OUI_FTL: u32 = 0x0090_6500;
/// `IXGBE_SFF_VENDOR_OUI_AVAGO`.
pub const OUI_AVAGO: u32 = 0x0017_6A00;
/// `IXGBE_SFF_VENDOR_OUI_INTEL`.
pub const OUI_INTEL: u32 = 0x001B_2100;

/// The identification bytes, as read from the module.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct SffId {
    /// Byte 0.
    pub identifier: u8,
    /// Byte 3.
    pub comp_10g: u8,
    /// Byte 6.
    pub comp_1g: u8,
    /// Byte 8.
    pub cable_tech: u8,
    /// Byte 12.
    pub bitrate_nominal: u8,
    /// Byte 60, read only when [`wants_cable_spec`] (0 otherwise).
    pub cable_spec: u8,
    /// Byte 14, read only when [`wants_sm_length`] (0 otherwise).
    pub sm_length_km: u8,
    /// Byte 15, read only when [`wants_sm_length`] (0 otherwise).
    pub sm_length_100m: u8,
    /// Bytes 37..40.
    pub oui: [u8; 3],
}

impl SffId {
    /// The identification bytes of a module EEPROM image (models, tests).
    #[must_use]
    pub fn from_eeprom(e: &[u8; 256]) -> Self {
        let mut s = Self {
            identifier: e[0],
            comp_10g: e[3],
            comp_1g: e[6],
            cable_tech: e[8],
            bitrate_nominal: e[12],
            oui: [e[0x25], e[0x26], e[0x27]],
            ..Self::default()
        };
        if wants_cable_spec(&s) {
            s.cable_spec = e[0x3C];
        }
        if wants_sm_length(&s) {
            s.sm_length_km = e[0x0E];
            s.sm_length_100m = e[0x0F];
        }
        s
    }

    /// The vendor OUI as Linux packs it (`vendor_oui`, byte 0 in 31:24).
    #[inline]
    #[must_use]
    pub const fn vendor_oui(&self) -> u32 {
        ((self.oui[0] as u32) << 24) | ((self.oui[1] as u32) << 16) | ((self.oui[2] as u32) << 8)
    }

    const fn passive(&self) -> bool {
        self.cable_tech & DA_PASSIVE_CABLE != 0
    }
    const fn active(&self) -> bool {
        self.cable_tech & DA_ACTIVE_CABLE != 0
    }
}

/// Does Linux read byte 60 (cable specification) for these bytes? Only
/// for an active (and not passive) direct-attach cable.
#[inline]
#[must_use]
pub const fn wants_cable_spec(s: &SffId) -> bool {
    !s.passive() && s.active()
}

/// Does Linux read bytes 14-15 (single-mode length)? Only for the 10G BX
/// candidate: no 10G codes, 12.5 GBd, no DA cable, and none of the
/// earlier branches matched.
#[inline]
#[must_use]
pub const fn wants_sm_length(s: &SffId) -> bool {
    !s.passive()
        && !s.active()
        && s.comp_10g & (BASESR_10G | BASELR_10G) == 0
        && s.comp_1g & (BASET_1G | BASESX_1G | BASELX_1G) == 0
        && !(s.comp_1g & BASEBX10 != 0 && s.bitrate_nominal == 0x0D)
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
    pub id: SffId,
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
pub const fn classify(s: &SffId, lan: u8, policy: SfpPolicy) -> Result<SfpModule, SfpReject> {
    if s.identifier != IDENTIFIER_SFP {
        return Err(SfpReject::NotSfp);
    }
    let kind = if s.passive() {
        Some(SfpKind::DaCu)
    } else if s.active() {
        if s.cable_spec & DA_SPEC_ACTIVE_LIMITING != 0 {
            Some(SfpKind::DaActLmt)
        } else {
            None
        }
    } else if s.comp_10g & (BASESR_10G | BASELR_10G) != 0 {
        Some(SfpKind::SrLr)
    } else if s.comp_1g & BASET_1G != 0 {
        Some(SfpKind::Cu1g)
    } else if s.comp_1g & BASESX_1G != 0 {
        Some(SfpKind::Sx1g)
    } else if s.comp_1g & BASELX_1G != 0 {
        Some(SfpKind::Lx1g)
    } else if s.comp_1g & BASEBX10 != 0 && s.bitrate_nominal == 0x0D {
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
    let multispeed = (s.comp_1g & BASESX_1G != 0 && s.comp_10g & BASESR_10G != 0)
        || (s.comp_1g & BASELX_1G != 0 && s.comp_10g & BASELR_10G != 0);
    let vendor = match s.vendor_oui() {
        OUI_TYCO if s.passive() => SfpVendor::PassiveTyco,
        OUI_FTL if s.active() => SfpVendor::FtlActive,
        OUI_FTL => SfpVendor::Ftl,
        OUI_AVAGO => SfpVendor::Avago,
        OUI_INTEL => SfpVendor::Intel,
        _ if s.passive() => SfpVendor::PassiveUnknown,
        _ if s.active() => SfpVendor::ActiveUnknown,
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
    if s.cable_tech & (DA_PASSIVE_CABLE | DA_ACTIVE_CABLE) != 0 {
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

    fn sr(oui: u32) -> SffId {
        SffId {
            identifier: IDENTIFIER_SFP,
            comp_10g: BASESR_10G,
            comp_1g: BASESX_1G,
            bitrate_nominal: 0x67,
            oui: [(oui >> 24) as u8, (oui >> 16) as u8, (oui >> 8) as u8],
            ..SffId::default()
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
        let da = SffId {
            identifier: 3,
            cable_tech: DA_PASSIVE_CABLE,
            oui: [0, 0x40, 0x76],
            ..SffId::default()
        };
        let m = classify(&da, 1, p).unwrap();
        assert_eq!((m.sfp_type(), m.vendor), (4, SfpVendor::PassiveTyco));
        let act = SffId {
            identifier: 3,
            cable_tech: DA_ACTIVE_CABLE,
            ..SffId::default()
        };
        assert!(wants_cable_spec(&act));
        assert_eq!(classify(&act, 0, p).unwrap().sfp_type(), SFP_TYPE_UNKNOWN);
        let lmt = SffId {
            cable_spec: DA_SPEC_ACTIVE_LIMITING,
            ..act
        };
        assert_eq!(classify(&lmt, 0, p).unwrap().sfp_type(), 7);
        // 1G modules are always allowed.
        let sx = SffId {
            identifier: 3,
            comp_1g: BASESX_1G,
            ..SffId::default()
        };
        assert_eq!(classify(&sx, 0, p).unwrap().kind, Some(SfpKind::Sx1g));
        let bx = SffId {
            identifier: 3,
            comp_1g: BASEBX10,
            bitrate_nominal: 0x0D,
            ..SffId::default()
        };
        assert_eq!(classify(&bx, 1, p).unwrap().sfp_type(), 16);
        let bx10 = SffId {
            identifier: 3,
            bitrate_nominal: 0x67,
            ..SffId::default()
        };
        assert!(wants_sm_length(&bx10));
        assert_eq!(classify(&bx10, 0, p), Err(SfpReject::No10gCodes));
        let bx10 = SffId {
            sm_length_km: 10,
            ..bx10
        };
        assert_eq!(classify(&bx10, 0, p).unwrap().kind, Some(SfpKind::Bx10g));
        // Nothing at all: refused; a QSFP: not an SFP.
        assert_eq!(
            classify(
                &SffId {
                    identifier: 3,
                    ..SffId::default()
                },
                0,
                p
            ),
            Err(SfpReject::No10gCodes)
        );
        assert_eq!(
            classify(
                &SffId {
                    identifier: 0xD,
                    ..SffId::default()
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
            let s = SffId { identifier: b[0], comp_10g: b[1], comp_1g: b[2], cable_tech: b[3], bitrate_nominal: b[4], cable_spec: b[5], sm_length_km: b[6], sm_length_100m: b[7], oui: [b[8], b[9], b[10]] };
            let r = classify(&s, lan, SfpPolicy { allow_any: any_, allow_unsupported: unsup });
            if r.is_ok() { prop_assert_eq!(s.identifier, IDENTIFIER_SFP); }
            if s.identifier == IDENTIFIER_SFP && s.cable_tech & (DA_PASSIVE_CABLE | DA_ACTIVE_CABLE) != 0 {
                prop_assert!(r.is_ok());
            }
        }
    }
}
