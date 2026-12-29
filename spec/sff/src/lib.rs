//! # halos-sff
//!
//! What an SFP or SFP+ module says about itself, as pure functions: the
//! serial ID page of SFF-8472 ("Management Interface for SFP+",
//! formerly SFF-8079's 256-byte page) at I2C address `0xA0`, the
//! diagnostics page at `0xA2`, and the decisions Linux's NIC drivers
//! make from those bytes before they classify a module their own way.
//! No registers, no waiting, no allocation: a `spec` crate (one external
//! specification family). How the bytes are fetched (a bit-banged
//! `I2CCTL` on ixgbe, the `I2CCMD` engine on igb) is the driver's.
//!
//! | Item | Contents | Linux |
//! |------|----------|-------|
//! | [`addr`] | the two I2C pages | `IXGBE_I2C_EEPROM_DEV_ADDR{,2}`, `E1000_I2CCMD_SFP_{DATA,DIAG}_ADDR` |
//! | [`byte`] | serial ID field offsets (SFF-8472 Table 4-1) | `IXGBE_SFF_*`, `E1000_SFF_*_OFFSET`, `IGB_SFF_8472_*` |
//! | [`identifier`], [`comp_10g`], [`eth`], [`cable`], [`cable_spec`], [`diag`] | the field values | `IXGBE_SFF_*`, `E1000_SFF_IDENTIFIER_*`, `struct e1000_sfp_flags` |
//! | [`Id`] | the identification bytes, decoded from a page image | `ixgbe_identify_sfp_module_generic()`'s reads |
//! | [`module_info`] | SFF-8079 or SFF-8472, and how many bytes ethtool may dump | `ixgbe_get_module_info()`, `igb_get_module_info()` |
//! | [`locate`] | an ethtool module-EEPROM offset as (page, byte) | `ixgbe_get_module_eeprom()`, `E1000_I2CCMD_SFP_DIAG_ADDR()` |
//!
//! ```
//! let mut page = [0u8; 256];
//! page[sff::byte::IDENTIFIER as usize] = sff::identifier::SFP;
//! page[sff::byte::COMP_CODES_10G as usize] = sff::comp_10g::BASE_SR;
//! page[sff::byte::DIAG_MON_TYPE as usize] = sff::diag::DDM_IMPLEMENTED;
//! page[sff::byte::SFF_8472_COMP as usize] = 0x01;
//! let id = sff::Id::from_page(&page);
//! assert!(id.is_sfp() && !id.is_passive_da());
//! let info = sff::module_info(page[0x5E], page[0x5C], sff::DdmPolicy::Required);
//! assert_eq!((info, info.eeprom_len()), (sff::Module::Sff8472, 512));
//! assert_eq!(sff::locate(300), Some((sff::addr::A2, 44)));
//! ```

#![no_std]
#![forbid(unsafe_code)]
#![warn(missing_docs)]

#[cfg(test)]
extern crate std;

#[cfg(kani)]
mod proofs;

/// The module's I2C pages, as 8-bit (write) addresses.
pub mod addr {
    /// The serial ID page (SFF-8472 §4; `IXGBE_I2C_EEPROM_DEV_ADDR`).
    pub const A0: u8 = 0xA0;
    /// The diagnostics page (SFF-8472 §9; `IXGBE_I2C_EEPROM_DEV_ADDR2`).
    pub const A2: u8 = 0xA2;
}

/// Byte offsets in the `0xA0` page (SFF-8472 Table 4-1).
pub mod byte {
    /// Physical device identifier (`IXGBE_SFF_IDENTIFIER`,
    /// `E1000_SFF_IDENTIFIER_OFFSET`).
    pub const IDENTIFIER: u8 = 0x00;
    /// 10G Ethernet compliance codes (`IXGBE_SFF_10GBE_COMP_CODES`).
    pub const COMP_CODES_10G: u8 = 0x03;
    /// Ethernet (1G/100M) compliance codes (`IXGBE_SFF_1GBE_COMP_CODES`,
    /// `E1000_SFF_ETH_FLAGS_OFFSET`).
    pub const COMP_CODES_ETH: u8 = 0x06;
    /// SFP+ cable technology (`IXGBE_SFF_CABLE_TECHNOLOGY`).
    pub const CABLE_TECHNOLOGY: u8 = 0x08;
    /// Nominal signalling rate in units of 100 MBd
    /// (`IXGBE_SFF_BITRATE_NOMINAL`).
    pub const BITRATE_NOMINAL: u8 = 0x0C;
    /// Single-mode fibre length in km (`IXGBE_SFF_SM_LENGTH_KM`).
    pub const SM_LENGTH_KM: u8 = 0x0E;
    /// Single-mode fibre length in units of 100 m
    /// (`IXGBE_SFF_SM_LENGTH_100M`).
    pub const SM_LENGTH_100M: u8 = 0x0F;
    /// Vendor IEEE OUI, first of three bytes (`IXGBE_SFF_VENDOR_OUI_BYTE0`).
    pub const VENDOR_OUI: u8 = 0x25;
    /// Cable specification compliance, for direct-attach cables
    /// (`IXGBE_SFF_CABLE_SPEC_COMP`).
    pub const CABLE_SPEC_COMP: u8 = 0x3C;
    /// Diagnostic monitoring type (`IXGBE_SFF_SFF_8472_SWAP`,
    /// `IGB_SFF_8472_SWAP`).
    pub const DIAG_MON_TYPE: u8 = 0x5C;
    /// SFF-8472 compliance revision (`IXGBE_SFF_SFF_8472_COMP`,
    /// `IGB_SFF_8472_COMP`).
    pub const SFF_8472_COMP: u8 = 0x5E;
}

/// Byte 0 values (SFF-8024 Table 4-1, as SFF-8472 quotes it).
pub mod identifier {
    /// A module soldered to the board (`E1000_SFF_IDENTIFIER_SFF`).
    pub const SFF: u8 = 0x02;
    /// A pluggable SFP/SFP+ (`IXGBE_SFF_IDENTIFIER_SFP`,
    /// `E1000_SFF_IDENTIFIER_SFP`).
    pub const SFP: u8 = 0x03;
    /// QSFP+ (`IXGBE_SFF_IDENTIFIER_QSFP_PLUS`): SFF-8436, not this page.
    pub const QSFP_PLUS: u8 = 0x0D;
}

/// Byte 3 bits 7:4, the 10G Ethernet compliance codes.
pub mod comp_10g {
    /// 10GBASE-SR (`IXGBE_SFF_10GBASESR_CAPABLE`).
    pub const BASE_SR: u8 = 0x10;
    /// 10GBASE-LR (`IXGBE_SFF_10GBASELR_CAPABLE`).
    pub const BASE_LR: u8 = 0x20;
    /// 10GBASE-LRM.
    pub const BASE_LRM: u8 = 0x40;
    /// 10GBASE-ER.
    pub const BASE_ER: u8 = 0x80;
}

/// Byte 6, the Ethernet compliance codes (`struct e1000_sfp_flags`, in
/// bit order).
pub mod eth {
    /// 1000BASE-SX (`IXGBE_SFF_1GBASESX_CAPABLE`, `e1000_base_sx`).
    pub const BASE_SX_1000: u8 = 0x01;
    /// 1000BASE-LX (`IXGBE_SFF_1GBASELX_CAPABLE`, `e1000_base_lx`).
    pub const BASE_LX_1000: u8 = 0x02;
    /// 1000BASE-CX (`e1000_base_cx`).
    pub const BASE_CX_1000: u8 = 0x04;
    /// 1000BASE-T (`IXGBE_SFF_1GBASET_CAPABLE`, `e1000_base_t`).
    pub const BASE_T_1000: u8 = 0x08;
    /// 100BASE-LX/LX10 (`e100_base_lx`).
    pub const BASE_LX_100: u8 = 0x10;
    /// 100BASE-FX (`e100_base_fx`).
    pub const BASE_FX_100: u8 = 0x20;
    /// BASE-BX10 (`IXGBE_SFF_BASEBX10_CAPABLE`; igb's `e10_base_bx10`).
    pub const BASE_BX10: u8 = 0x40;
    /// BASE-PX (`e10_base_px`).
    pub const BASE_PX: u8 = 0x80;
}

/// Byte 8, SFP+ cable technology.
pub mod cable {
    /// Passive direct-attach cable (`IXGBE_SFF_DA_PASSIVE_CABLE`).
    pub const PASSIVE: u8 = 0x04;
    /// Active direct-attach cable (`IXGBE_SFF_DA_ACTIVE_CABLE`).
    pub const ACTIVE: u8 = 0x08;
}

/// Byte 60 for an active cable: specification compliance.
pub mod cable_spec {
    /// Limiting active cable (`IXGBE_SFF_DA_SPEC_ACTIVE_LIMITING`).
    pub const ACTIVE_LIMITING: u8 = 0x04;
}

/// Byte 92, the diagnostic monitoring type.
pub mod diag {
    /// Digital diagnostic monitoring implemented
    /// (`IXGBE_SFF_DDM_IMPLEMENTED`).
    pub const DDM_IMPLEMENTED: u8 = 0x40;
    /// The `0xA2` page needs an address change sequence
    /// (`IXGBE_SFF_ADDRESSING_MODE`, `IGB_SFF_ADDRESSING_MODE`), which
    /// neither Linux driver performs.
    pub const ADDRESS_CHANGE: u8 = 0x04;
}

/// Byte 94 value for "SFF-8472 not supported" (`IXGBE_SFF_SFF_8472_UNSUP`,
/// `IGB_SFF_8472_UNSUP`).
pub const SFF_8472_UNSUPPORTED: u8 = 0x00;

/// The identification bytes of the `0xA0` page a NIC driver classifies
/// a module by.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Id {
    /// Byte 0 ([`identifier`]).
    pub identifier: u8,
    /// Byte 3 ([`comp_10g`]).
    pub comp_10g: u8,
    /// Byte 6 ([`eth`]).
    pub comp_1g: u8,
    /// Byte 8 ([`cable`]).
    pub cable_tech: u8,
    /// Byte 12, nominal rate in 100 MBd.
    pub bitrate_nominal: u8,
    /// Byte 60 ([`cable_spec`]).
    pub cable_spec: u8,
    /// Byte 14.
    pub sm_length_km: u8,
    /// Byte 15.
    pub sm_length_100m: u8,
    /// Bytes 37..40.
    pub oui: [u8; 3],
}

impl Id {
    /// Every identification byte of a `0xA0` page image.
    #[must_use]
    pub const fn from_page(p: &[u8; 256]) -> Self {
        Self {
            identifier: p[byte::IDENTIFIER as usize],
            comp_10g: p[byte::COMP_CODES_10G as usize],
            comp_1g: p[byte::COMP_CODES_ETH as usize],
            cable_tech: p[byte::CABLE_TECHNOLOGY as usize],
            bitrate_nominal: p[byte::BITRATE_NOMINAL as usize],
            cable_spec: p[byte::CABLE_SPEC_COMP as usize],
            sm_length_km: p[byte::SM_LENGTH_KM as usize],
            sm_length_100m: p[byte::SM_LENGTH_100M as usize],
            oui: [
                p[byte::VENDOR_OUI as usize],
                p[byte::VENDOR_OUI as usize + 1],
                p[byte::VENDOR_OUI as usize + 2],
            ],
        }
    }

    /// The vendor OUI as Linux packs it (`vendor_oui`: byte 37 in bits
    /// 31:24, byte 39 in 15:8, 7:0 clear).
    #[inline]
    #[must_use]
    pub const fn vendor_oui(&self) -> u32 {
        ((self.oui[0] as u32) << 24) | ((self.oui[1] as u32) << 16) | ((self.oui[2] as u32) << 8)
    }

    /// A pluggable SFP ([`identifier::SFP`]).
    #[inline]
    #[must_use]
    pub const fn is_sfp(&self) -> bool {
        self.identifier == identifier::SFP
    }

    /// A passive direct-attach cable.
    #[inline]
    #[must_use]
    pub const fn is_passive_da(&self) -> bool {
        self.cable_tech & cable::PASSIVE != 0
    }

    /// An active direct-attach cable.
    #[inline]
    #[must_use]
    pub const fn is_active_da(&self) -> bool {
        self.cable_tech & cable::ACTIVE != 0
    }
}

/// What ethtool reports a module as (`ETH_MODULE_SFF_8079`,
/// `ETH_MODULE_SFF_8472`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Module {
    /// The `0xA0` page only.
    Sff8079,
    /// Both pages.
    Sff8472,
}

impl Module {
    /// How many bytes ethtool may dump (`ETH_MODULE_SFF_8079_LEN`,
    /// `ETH_MODULE_SFF_8472_LEN`).
    #[inline]
    #[must_use]
    pub const fn eeprom_len(self) -> u16 {
        match self {
            Self::Sff8079 => 256,
            Self::Sff8472 => 512,
        }
    }
}

/// Whether the `0xA2` page also needs [`diag::DDM_IMPLEMENTED`]: ixgbe
/// checks it, igb does not.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum DdmPolicy {
    /// `ixgbe_get_module_info()`.
    Required,
    /// `igb_get_module_info()`.
    Ignored,
}

/// The module-info decision from byte 94 (`sff8472_rev`) and byte 92
/// (`addr_mode`): SFF-8472 unless the module claims no revision, needs
/// the address change neither driver performs, or (under
/// [`DdmPolicy::Required`]) has no diagnostics.
#[inline]
#[must_use]
pub const fn module_info(sff8472_rev: u8, diag_mon_type: u8, ddm: DdmPolicy) -> Module {
    let page_swap = diag_mon_type & diag::ADDRESS_CHANGE != 0;
    let no_ddm = matches!(ddm, DdmPolicy::Required) && diag_mon_type & diag::DDM_IMPLEMENTED == 0;
    if sff8472_rev == SFF_8472_UNSUPPORTED || page_swap || no_ddm {
        Module::Sff8079
    } else {
        Module::Sff8472
    }
}

/// Where byte `offset` of an ethtool module-EEPROM dump lives: the
/// `0xA0` page for 0..256, the `0xA2` page for 256..512, `None` beyond.
#[inline]
#[must_use]
pub const fn locate(offset: u16) -> Option<(u8, u8)> {
    match offset {
        0..=255 => Some((addr::A0, offset as u8)),
        256..=511 => Some((addr::A2, (offset - 256) as u8)),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn module_info_follows_both_drivers() {
        use DdmPolicy::*;
        assert_eq!(
            module_info(0, diag::DDM_IMPLEMENTED, Ignored),
            Module::Sff8079
        );
        assert_eq!(module_info(1, 0, Ignored), Module::Sff8472);
        assert_eq!(module_info(1, 0, Required), Module::Sff8079);
        assert_eq!(
            module_info(1, diag::DDM_IMPLEMENTED, Required),
            Module::Sff8472
        );
        assert_eq!(
            module_info(1, diag::DDM_IMPLEMENTED | diag::ADDRESS_CHANGE, Required),
            Module::Sff8079
        );
        assert_eq!(
            (Module::Sff8079.eeprom_len(), Module::Sff8472.eeprom_len()),
            (256, 512)
        );
    }

    #[test]
    fn flags_are_linux_bit_order() {
        // struct e1000_sfp_flags: sx, lx, cx, t, 100lx, 100fx, bx10, px.
        let all = [
            eth::BASE_SX_1000,
            eth::BASE_LX_1000,
            eth::BASE_CX_1000,
            eth::BASE_T_1000,
            eth::BASE_LX_100,
            eth::BASE_FX_100,
            eth::BASE_BX10,
            eth::BASE_PX,
        ];
        for (i, b) in all.iter().enumerate() {
            assert_eq!(*b, 1 << i);
        }
    }

    proptest! {
        /// `from_page` takes each field from its Table 4-1 offset.
        #[test]
        fn from_page_reads_the_offsets(p in proptest::collection::vec(any::<u8>(), 256)) {
            let p: [u8; 256] = p.try_into().unwrap();
            let id = Id::from_page(&p);
            prop_assert_eq!(id.identifier, p[0]);
            prop_assert_eq!(id.comp_10g, p[3]);
            prop_assert_eq!(id.comp_1g, p[6]);
            prop_assert_eq!(id.cable_tech, p[8]);
            prop_assert_eq!(id.bitrate_nominal, p[12]);
            prop_assert_eq!((id.sm_length_km, id.sm_length_100m), (p[14], p[15]));
            prop_assert_eq!(id.oui, [p[37], p[38], p[39]]);
            prop_assert_eq!(id.cable_spec, p[60]);
            prop_assert_eq!(id.vendor_oui().to_be_bytes(), [p[37], p[38], p[39], 0]);
        }

        /// `locate` is the linear map ethtool and `E1000_I2CCMD_SFP_DIAG_ADDR`
        /// use: page `0xA2` starts at 256.
        #[test]
        fn locate_is_linear(o in any::<u16>()) {
            match locate(o) {
                Some((a, b)) => {
                    prop_assert!(o < 512);
                    prop_assert_eq!(u16::from(b) + if a == addr::A2 { 256 } else { 0 }, o);
                }
                None => prop_assert!(o >= 512),
            }
        }
    }
}
