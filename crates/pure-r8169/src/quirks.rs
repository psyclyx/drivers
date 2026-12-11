//! Device identity: Linux `enum mac_version` (`r8169.h`), `rtl_chip_infos`,
//! `rtl_chip_infos_extended`, `rtl8169_get_chip_version()`,
//! `rtl8169_pci_tbl`, `rtl_jumbo_max()`, `rtl_get_dash_type()` and the
//! family predicates (`rtl_is_8125()`, `rtl_is_8168evl_up()`,
//! `rtl_supports_eee()`, `rtl_chip_supports_csum_v2()`), as data.
//!
//! The chip is identified from `TxConfig` bits 31:20 (`xid`), not from the
//! PCI id: `rtl8169_pci_tbl` only says which functions the driver binds and
//! whether the part is a 100 Mbit one (`RTL_CFG_NO_GBIT`). Everything else
//! keys on [`MacVersion`].

use pure_hw::{PciId, flags};

flags! {
    /// Per-PCI-id configuration, bit-compatible with `rtl8169_pci_tbl`'s
    /// `driver_data`.
    pub struct Quirks(u32) {
        /// `RTL_CFG_NO_GBIT`: a 1 Gbit MAC with a 100 Mbit PHY (RTL8101/8102/8103/8105/8106/8107, PCI id `0x8136`).
        NO_GBIT = 0, "RTL_CFG_NO_GBIT";
    }
}

/// `enum mac_version` with Linux's numbering (`RTL_GIGA_MAC_VER_nn`);
/// versions whose support Linux removed (01, 11, 12, 13, 16, 27, 41, 45,
/// 47, 49, 50, 60) are absent. Ordering comparisons are meaningful: Linux
/// compares with `>=` and `...` ranges throughout.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
#[repr(u8)]
#[allow(missing_docs)]
pub enum MacVersion {
    V02 = 2,
    V03 = 3,
    V04 = 4,
    V05 = 5,
    V06 = 6,
    V07 = 7,
    V08 = 8,
    V09 = 9,
    V10 = 10,
    V14 = 14,
    V17 = 17,
    V18 = 18,
    V19 = 19,
    V20 = 20,
    V21 = 21,
    V22 = 22,
    V23 = 23,
    V24 = 24,
    V25 = 25,
    V26 = 26,
    V28 = 28,
    V29 = 29,
    V30 = 30,
    V31 = 31,
    V32 = 32,
    V33 = 33,
    V34 = 34,
    V35 = 35,
    V36 = 36,
    V37 = 37,
    V38 = 38,
    V39 = 39,
    V40 = 40,
    V42 = 42,
    V43 = 43,
    V44 = 44,
    V46 = 46,
    V48 = 48,
    V51 = 51,
    V52 = 52,
    V61 = 61,
    V63 = 63,
    V64 = 64,
    V65 = 65,
    V66 = 66,
    V70 = 70,
    V80 = 80,
}

use MacVersion as V;

impl MacVersion {
    /// Every supported version, ascending.
    pub const ALL: &'static [MacVersion] = &[
        V::V02,
        V::V03,
        V::V04,
        V::V05,
        V::V06,
        V::V07,
        V::V08,
        V::V09,
        V::V10,
        V::V14,
        V::V17,
        V::V18,
        V::V19,
        V::V20,
        V::V21,
        V::V22,
        V::V23,
        V::V24,
        V::V25,
        V::V26,
        V::V28,
        V::V29,
        V::V30,
        V::V31,
        V::V32,
        V::V33,
        V::V34,
        V::V35,
        V::V36,
        V::V37,
        V::V38,
        V::V39,
        V::V40,
        V::V42,
        V::V43,
        V::V44,
        V::V46,
        V::V48,
        V::V51,
        V::V52,
        V::V61,
        V::V63,
        V::V64,
        V::V65,
        V::V66,
        V::V70,
        V::V80,
    ];
    /// `RTL_GIGA_MAC_VER_LAST`.
    pub const LAST: MacVersion = V::V80;

    /// The `nn` of `RTL_GIGA_MAC_VER_nn`.
    #[inline]
    #[must_use]
    pub const fn number(self) -> u8 {
        self as u8
    }
    /// `lo <= self <= hi` (Linux `case RTL_GIGA_MAC_VER_lo ... RTL_GIGA_MAC_VER_hi`).
    #[inline]
    #[must_use]
    pub const fn in_range(self, lo: MacVersion, hi: MacVersion) -> bool {
        self as u8 >= lo as u8 && self as u8 <= hi as u8
    }
    /// `rtl_is_8125()`: `mac_version >= RTL_GIGA_MAC_VER_61`.
    #[inline]
    #[must_use]
    pub const fn is_8125(self) -> bool {
        self as u8 >= V::V61 as u8
    }
    /// `mac_version <= RTL_GIGA_MAC_VER_06`: the PCI RTL8169/8110 parts.
    #[inline]
    #[must_use]
    pub const fn is_8169(self) -> bool {
        self as u8 <= V::V06 as u8
    }
    /// `rtl_is_8168evl_up()`: `>= VER_34 && != VER_39 && <= VER_52`.
    #[inline]
    #[must_use]
    pub const fn is_8168evl_up(self) -> bool {
        self.in_range(V::V34, V::V52) && !matches!(self, V::V39)
    }
    /// `rtl_supports_eee()`: `>= VER_34 && != VER_37 && != VER_39`.
    #[inline]
    #[must_use]
    pub const fn supports_eee(self) -> bool {
        self as u8 >= V::V34 as u8 && !matches!(self, V::V37 | V::V39)
    }
    /// `rtl_chip_supports_csum_v2()`: "Versions RTL8102e and from RTL8168c
    /// onwards support csum_v2" (everything but 02..06 and 10..17).
    #[inline]
    #[must_use]
    pub const fn supports_csum_v2(self) -> bool {
        !(self.in_range(V::V02, V::V06) || self.in_range(V::V10, V::V17))
    }
    /// Which MDIO protocol `rtl_writephy()`/`rtl_readphy()` use.
    #[inline]
    #[must_use]
    pub const fn phy_access(self) -> PhyAccess {
        match self {
            V::V28 | V::V31 => PhyAccess::Dp2,
            v if v as u8 >= V::V40 as u8 => PhyAccess::GphyOcp,
            _ => PhyAccess::Phyar,
        }
    }
    /// `rtl_jumbo_max()`: the largest MTU, 0 when `NO_GBIT` ("Non-GBit
    /// versions don't support jumbo frames").
    #[must_use]
    pub const fn jumbo_max(self, gmii: bool) -> u32 {
        if !gmii {
            return 0;
        }
        match self {
            v if v.in_range(V::V02, V::V06) => JUMBO_7K,
            V::V17 => JUMBO_4K,
            v if v.in_range(V::V18, V::V24) => JUMBO_6K,
            v if v.is_8125() => JUMBO_16K,
            _ => JUMBO_9K,
        }
    }
    /// `rtl_get_dash_type()`; `revision` is `PCI_REVISION_ID` (8127A rev
    /// 0x04 has DASH).
    #[must_use]
    pub const fn dash_type(self, revision: u8) -> DashType {
        match self {
            V::V28 | V::V31 => DashType::Dp,
            V::V51 | V::V52 => DashType::Ep,
            V::V66 => DashType::Bp25,
            V::V80 if revision == 0x04 => DashType::Bp25,
            _ => DashType::None,
        }
    }
    /// `rtl_hw_support_rss()`: only RTL8127A.
    #[inline]
    #[must_use]
    pub const fn supports_rss(self) -> bool {
        matches!(self, V::V80)
    }
    /// `get_max_irq_nvecs()`: 32 on RTL8127A, 1 elsewhere.
    #[inline]
    #[must_use]
    pub const fn max_irq_vectors(self) -> u32 {
        if matches!(self, V::V80) { 32 } else { 1 }
    }
    /// `RTL_GIGA_MAC_VER_nn` as text.
    #[must_use]
    pub const fn linux_name(self) -> &'static str {
        match self {
            V::V02 => "RTL_GIGA_MAC_VER_02",
            V::V03 => "RTL_GIGA_MAC_VER_03",
            V::V04 => "RTL_GIGA_MAC_VER_04",
            V::V05 => "RTL_GIGA_MAC_VER_05",
            V::V06 => "RTL_GIGA_MAC_VER_06",
            V::V07 => "RTL_GIGA_MAC_VER_07",
            V::V08 => "RTL_GIGA_MAC_VER_08",
            V::V09 => "RTL_GIGA_MAC_VER_09",
            V::V10 => "RTL_GIGA_MAC_VER_10",
            V::V14 => "RTL_GIGA_MAC_VER_14",
            V::V17 => "RTL_GIGA_MAC_VER_17",
            V::V18 => "RTL_GIGA_MAC_VER_18",
            V::V19 => "RTL_GIGA_MAC_VER_19",
            V::V20 => "RTL_GIGA_MAC_VER_20",
            V::V21 => "RTL_GIGA_MAC_VER_21",
            V::V22 => "RTL_GIGA_MAC_VER_22",
            V::V23 => "RTL_GIGA_MAC_VER_23",
            V::V24 => "RTL_GIGA_MAC_VER_24",
            V::V25 => "RTL_GIGA_MAC_VER_25",
            V::V26 => "RTL_GIGA_MAC_VER_26",
            V::V28 => "RTL_GIGA_MAC_VER_28",
            V::V29 => "RTL_GIGA_MAC_VER_29",
            V::V30 => "RTL_GIGA_MAC_VER_30",
            V::V31 => "RTL_GIGA_MAC_VER_31",
            V::V32 => "RTL_GIGA_MAC_VER_32",
            V::V33 => "RTL_GIGA_MAC_VER_33",
            V::V34 => "RTL_GIGA_MAC_VER_34",
            V::V35 => "RTL_GIGA_MAC_VER_35",
            V::V36 => "RTL_GIGA_MAC_VER_36",
            V::V37 => "RTL_GIGA_MAC_VER_37",
            V::V38 => "RTL_GIGA_MAC_VER_38",
            V::V39 => "RTL_GIGA_MAC_VER_39",
            V::V40 => "RTL_GIGA_MAC_VER_40",
            V::V42 => "RTL_GIGA_MAC_VER_42",
            V::V43 => "RTL_GIGA_MAC_VER_43",
            V::V44 => "RTL_GIGA_MAC_VER_44",
            V::V46 => "RTL_GIGA_MAC_VER_46",
            V::V48 => "RTL_GIGA_MAC_VER_48",
            V::V51 => "RTL_GIGA_MAC_VER_51",
            V::V52 => "RTL_GIGA_MAC_VER_52",
            V::V61 => "RTL_GIGA_MAC_VER_61",
            V::V63 => "RTL_GIGA_MAC_VER_63",
            V::V64 => "RTL_GIGA_MAC_VER_64",
            V::V65 => "RTL_GIGA_MAC_VER_65",
            V::V66 => "RTL_GIGA_MAC_VER_66",
            V::V70 => "RTL_GIGA_MAC_VER_70",
            V::V80 => "RTL_GIGA_MAC_VER_80",
        }
    }
}

/// Which MDIO protocol a chip's PHY is reached through (`rtl_writephy()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyAccess {
    /// `r8169_mdio_write()`: the `PHYAR` window.
    Phyar,
    /// `r8168dp_2_mdio_write()`: `PHYAR` gated by bit 17 of `0xd0` (8168dp).
    Dp2,
    /// `r8168g_mdio_write()`: the `GPHY_OCP` window with `ocp_base` paging (8168g+).
    GphyOcp,
}

/// `enum rtl_dash_type`: which out-of-band management firmware the chip
/// carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DashType {
    /// `RTL_DASH_NONE`.
    None,
    /// `RTL_DASH_DP` (8168dp).
    Dp,
    /// `RTL_DASH_EP` (8168ep, 8117).
    Ep,
    /// `RTL_DASH_25_BP` (8125BP, 8127A rev 4).
    Bp25,
}

/// `VLAN_ETH_HLEN`.
pub const VLAN_ETH_HLEN: u32 = 18;
/// `ETH_FCS_LEN`.
pub const ETH_FCS_LEN: u32 = 4;
/// `ETH_DATA_LEN`.
pub const ETH_DATA_LEN: u32 = 1500;
/// `ETH_ZLEN`.
pub const ETH_ZLEN: u32 = 60;
/// `ETH_HLEN`.
pub const ETH_HLEN: u32 = 14;
/// `JUMBO_4K`: `4 * SZ_1K - VLAN_ETH_HLEN - ETH_FCS_LEN`.
pub const JUMBO_4K: u32 = 4 * 1024 - VLAN_ETH_HLEN - ETH_FCS_LEN;
/// `JUMBO_6K`.
pub const JUMBO_6K: u32 = 6 * 1024 - VLAN_ETH_HLEN - ETH_FCS_LEN;
/// `JUMBO_7K`.
pub const JUMBO_7K: u32 = 7 * 1024 - VLAN_ETH_HLEN - ETH_FCS_LEN;
/// `JUMBO_9K`.
pub const JUMBO_9K: u32 = 9 * 1024 - VLAN_ETH_HLEN - ETH_FCS_LEN;
/// `JUMBO_16K`.
pub const JUMBO_16K: u32 = 16 * 1024 - VLAN_ETH_HLEN - ETH_FCS_LEN;

/// One row of `rtl_chip_infos`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ChipInfo {
    /// Bits of `xid` to compare.
    pub mask: u32,
    /// What they must equal.
    pub val: u32,
    /// The version.
    pub mac_version: MacVersion,
    /// Linux's product name.
    pub name: &'static str,
    /// The PHY firmware file this version wants (`fw_name`), if any.
    pub fw_name: Option<&'static str>,
}

const fn row(
    mask: u32,
    val: u32,
    v: MacVersion,
    name: &'static str,
    fw: Option<&'static str>,
) -> ChipInfo {
    ChipInfo {
        mask,
        val,
        mac_version: v,
        name,
        fw_name: fw,
    }
}

/// Firmware file names (`FIRMWARE_*`).
pub mod firmware {
    #![allow(missing_docs)]
    pub const FIRMWARE_8168D_1: &str = "rtl_nic/rtl8168d-1.fw";
    pub const FIRMWARE_8168D_2: &str = "rtl_nic/rtl8168d-2.fw";
    pub const FIRMWARE_8168E_1: &str = "rtl_nic/rtl8168e-1.fw";
    pub const FIRMWARE_8168E_2: &str = "rtl_nic/rtl8168e-2.fw";
    pub const FIRMWARE_8168E_3: &str = "rtl_nic/rtl8168e-3.fw";
    pub const FIRMWARE_8168F_1: &str = "rtl_nic/rtl8168f-1.fw";
    pub const FIRMWARE_8168F_2: &str = "rtl_nic/rtl8168f-2.fw";
    pub const FIRMWARE_8105E_1: &str = "rtl_nic/rtl8105e-1.fw";
    pub const FIRMWARE_8402_1: &str = "rtl_nic/rtl8402-1.fw";
    pub const FIRMWARE_8411_1: &str = "rtl_nic/rtl8411-1.fw";
    pub const FIRMWARE_8411_2: &str = "rtl_nic/rtl8411-2.fw";
    pub const FIRMWARE_8106E_1: &str = "rtl_nic/rtl8106e-1.fw";
    pub const FIRMWARE_8106E_2: &str = "rtl_nic/rtl8106e-2.fw";
    pub const FIRMWARE_8168G_2: &str = "rtl_nic/rtl8168g-2.fw";
    pub const FIRMWARE_8168G_3: &str = "rtl_nic/rtl8168g-3.fw";
    pub const FIRMWARE_8168H_2: &str = "rtl_nic/rtl8168h-2.fw";
    pub const FIRMWARE_8168FP_3: &str = "rtl_nic/rtl8168fp-3.fw";
    pub const FIRMWARE_8107E_2: &str = "rtl_nic/rtl8107e-2.fw";
    pub const FIRMWARE_8125A_3: &str = "rtl_nic/rtl8125a-3.fw";
    pub const FIRMWARE_8125B_2: &str = "rtl_nic/rtl8125b-2.fw";
    pub const FIRMWARE_8125D_1: &str = "rtl_nic/rtl8125d-1.fw";
    pub const FIRMWARE_8125D_2: &str = "rtl_nic/rtl8125d-2.fw";
    pub const FIRMWARE_8125K_1: &str = "rtl_nic/rtl8125k-1.fw";
    pub const FIRMWARE_8125BP_2: &str = "rtl_nic/rtl8125bp-2.fw";
    pub const FIRMWARE_8125CP_1: &str = "rtl_nic/rtl8125cp-1.fw";
    pub const FIRMWARE_9151A_1: &str = "rtl_nic/rtl9151a-1.fw";
    pub const FIRMWARE_8126A_2: &str = "rtl_nic/rtl8126a-2.fw";
    pub const FIRMWARE_8126A_3: &str = "rtl_nic/rtl8126a-3.fw";
    pub const FIRMWARE_8127A_1: &str = "rtl_nic/rtl8127a-1.fw";
}

use firmware as fw;

/// Linux `rtl_chip_infos`, in order (the first row whose `mask` selects
/// `val` wins), without the two sentinel rows: the extended-id marker
/// (`0x7cf, 0x7c8`) is [`EXTENDED_XID`] and the catch-all is "no match".
pub const CHIP_INFOS: &[ChipInfo] = &[
    // 8127A family.
    row(0x7cf, 0x6c9, V::V80, "RTL8127A", Some(fw::FIRMWARE_8127A_1)),
    // 8126A family.
    row(0x7cf, 0x64a, V::V70, "RTL8126A", Some(fw::FIRMWARE_8126A_3)),
    row(0x7cf, 0x649, V::V70, "RTL8126A", Some(fw::FIRMWARE_8126A_2)),
    // 8125BP family.
    row(
        0x7cf,
        0x681,
        V::V66,
        "RTL8125BP",
        Some(fw::FIRMWARE_8125BP_2),
    ),
    // 8125CP family.
    row(
        0x7cf,
        0x708,
        V::V65,
        "RTL8125CP",
        Some(fw::FIRMWARE_8125CP_1),
    ),
    // 8125D family.
    row(0x7cf, 0x68b, V::V64, "RTL9151A", Some(fw::FIRMWARE_9151A_1)),
    row(0x7cf, 0x68a, V::V64, "RTL8125K", Some(fw::FIRMWARE_8125K_1)),
    row(0x7cf, 0x689, V::V64, "RTL8125D", Some(fw::FIRMWARE_8125D_2)),
    row(0x7cf, 0x688, V::V64, "RTL8125D", Some(fw::FIRMWARE_8125D_1)),
    // 8125B family.
    row(0x7cf, 0x641, V::V63, "RTL8125B", Some(fw::FIRMWARE_8125B_2)),
    // 8125A family.
    row(0x7cf, 0x609, V::V61, "RTL8125A", Some(fw::FIRMWARE_8125A_3)),
    // RTL8117.
    row(0x7cf, 0x54b, V::V52, "RTL8168fp/RTL8117", None),
    row(
        0x7cf,
        0x54a,
        V::V52,
        "RTL8168fp/RTL8117",
        Some(fw::FIRMWARE_8168FP_3),
    ),
    // 8168EP family.
    row(0x7cf, 0x502, V::V51, "RTL8168ep/8111ep", None),
    // 8168H family.
    row(
        0x7cf,
        0x541,
        V::V46,
        "RTL8168h/8111h",
        Some(fw::FIRMWARE_8168H_2),
    ),
    // Realtek calls it RTL8168M, but it's handled like RTL8168H.
    row(0x7cf, 0x6c0, V::V46, "RTL8168M", Some(fw::FIRMWARE_8168H_2)),
    // 8168G family.
    row(0x7cf, 0x5c8, V::V44, "RTL8411b", Some(fw::FIRMWARE_8411_2)),
    row(
        0x7cf,
        0x509,
        V::V42,
        "RTL8168gu/8111gu",
        Some(fw::FIRMWARE_8168G_3),
    ),
    row(
        0x7cf,
        0x4c0,
        V::V40,
        "RTL8168g/8111g",
        Some(fw::FIRMWARE_8168G_2),
    ),
    // 8168F family.
    row(0x7c8, 0x488, V::V38, "RTL8411", Some(fw::FIRMWARE_8411_1)),
    row(
        0x7cf,
        0x481,
        V::V36,
        "RTL8168f/8111f",
        Some(fw::FIRMWARE_8168F_2),
    ),
    row(
        0x7cf,
        0x480,
        V::V35,
        "RTL8168f/8111f",
        Some(fw::FIRMWARE_8168F_1),
    ),
    // 8168E family.
    row(
        0x7c8,
        0x2c8,
        V::V34,
        "RTL8168evl/8111evl",
        Some(fw::FIRMWARE_8168E_3),
    ),
    row(
        0x7cf,
        0x2c1,
        V::V32,
        "RTL8168e/8111e",
        Some(fw::FIRMWARE_8168E_1),
    ),
    row(
        0x7c8,
        0x2c0,
        V::V33,
        "RTL8168e/8111e",
        Some(fw::FIRMWARE_8168E_2),
    ),
    // 8168D family.
    row(
        0x7cf,
        0x281,
        V::V25,
        "RTL8168d/8111d",
        Some(fw::FIRMWARE_8168D_1),
    ),
    row(
        0x7c8,
        0x280,
        V::V26,
        "RTL8168d/8111d",
        Some(fw::FIRMWARE_8168D_2),
    ),
    // 8168DP family.
    row(0x7cf, 0x28a, V::V28, "RTL8168dp/8111dp", None),
    row(0x7cf, 0x28b, V::V31, "RTL8168dp/8111dp", None),
    // 8168C family.
    row(0x7cf, 0x3c9, V::V23, "RTL8168cp/8111cp", None),
    row(0x7cf, 0x3c8, V::V18, "RTL8168cp/8111cp", None),
    row(0x7c8, 0x3c8, V::V24, "RTL8168cp/8111cp", None),
    row(0x7cf, 0x3c0, V::V19, "RTL8168c/8111c", None),
    row(0x7cf, 0x3c2, V::V20, "RTL8168c/8111c", None),
    row(0x7cf, 0x3c3, V::V21, "RTL8168c/8111c", None),
    row(0x7c8, 0x3c0, V::V22, "RTL8168c/8111c", None),
    // 8168B family.
    row(0x7c8, 0x380, V::V17, "RTL8168b/8111b", None),
    // 8101 family.
    row(0x7c8, 0x448, V::V39, "RTL8106e", Some(fw::FIRMWARE_8106E_1)),
    row(0x7c8, 0x440, V::V37, "RTL8402", Some(fw::FIRMWARE_8402_1)),
    row(0x7cf, 0x409, V::V29, "RTL8105e", Some(fw::FIRMWARE_8105E_1)),
    row(0x7c8, 0x408, V::V30, "RTL8105e", Some(fw::FIRMWARE_8105E_1)),
    row(0x7cf, 0x349, V::V08, "RTL8102e", None),
    row(0x7cf, 0x249, V::V08, "RTL8102e", None),
    row(0x7cf, 0x348, V::V07, "RTL8102e", None),
    row(0x7cf, 0x248, V::V07, "RTL8102e", None),
    row(0x7cf, 0x240, V::V14, "RTL8401", None),
    row(0x7c8, 0x348, V::V09, "RTL8102e/RTL8103e", None),
    row(0x7c8, 0x248, V::V09, "RTL8102e/RTL8103e", None),
    row(0x7c8, 0x340, V::V10, "RTL8101e/RTL8100e", None),
    // 8110 family.
    row(0xfc8, 0x980, V::V06, "RTL8169sc/8110sc", None),
    row(0xfc8, 0x180, V::V05, "RTL8169sc/8110sc", None),
    row(0xfc8, 0x100, V::V04, "RTL8169sb/8110sb", None),
    row(0xfc8, 0x040, V::V03, "RTL8110s", None),
    row(0xfc8, 0x008, V::V02, "RTL8169s", None),
];

/// The `rtl_chip_infos` row `{ 0x7cf, 0x7c8, RTL_GIGA_MAC_VER_EXTENDED }`:
/// an `xid` matching it means "read `TX_CONFIG_V2` and look in
/// [`CHIP_INFOS_EXTENDED`]".
pub const EXTENDED_XID: (u32, u32) = (0x7cf, 0x7c8);

/// Linux `rtl_chip_infos_extended`, without its catch-all.
pub const CHIP_INFOS_EXTENDED: &[ChipInfo] = &[row(
    0x7fff_ffff,
    0x0000_0000,
    V::V64,
    "RTL9151AS",
    Some(fw::FIRMWARE_9151A_1),
)];

/// "Chips combining a 1Gbps MAC with a 100Mbps PHY": the row
/// `rtl8169_get_chip_version()` substitutes for `VER_42` without GMII.
pub const RTL8106EUS: ChipInfo = row(0, 0, V::V43, "RTL8106eus", Some(fw::FIRMWARE_8106E_2));
/// The row substituted for `VER_46` without GMII.
pub const RTL8107E: ChipInfo = row(0, 0, V::V48, "RTL8107e", Some(fw::FIRMWARE_8107E_2));

/// What `rtl8169_get_chip_version()` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ChipLookup {
    /// A supported version.
    Chip(ChipInfo),
    /// The extended-id marker: look up `TX_CONFIG_V2` with
    /// [`extended_chip_version`].
    Extended,
    /// The catch-all (`RTL_GIGA_MAC_NONE`).
    Unknown,
}

/// `rtl8169_get_chip_version(xid, gmii)`: the first row of
/// [`CHIP_INFOS`] whose `mask` selects `val`, then the 100 Mbit
/// substitutions for `VER_42`/`VER_46`.
#[must_use]
pub fn chip_version(xid: u32, gmii: bool) -> ChipLookup {
    for r in CHIP_INFOS {
        if xid & r.mask == r.val {
            return ChipLookup::Chip(match (r.mac_version, gmii) {
                (V::V42, false) => RTL8106EUS,
                (V::V46, false) => RTL8107E,
                _ => *r,
            });
        }
    }
    if xid & EXTENDED_XID.0 == EXTENDED_XID.1 {
        return ChipLookup::Extended;
    }
    ChipLookup::Unknown
}

/// `rtl8169_get_extended_chip_version(xid2)`.
#[must_use]
pub fn extended_chip_version(xid2: u32) -> Option<ChipInfo> {
    CHIP_INFOS_EXTENDED
        .iter()
        .find(|r| xid2 & r.mask == r.val)
        .copied()
}

/// PCI vendor ids that appear in `rtl8169_pci_tbl` (`PCI_VENDOR_ID_*`).
pub mod vendor {
    #![allow(missing_docs)]
    pub const REALTEK: u16 = 0x10ec;
    pub const NCUBE: u16 = 0x10ff;
    pub const DLINK: u16 = 0x1186;
    pub const AT: u16 = 0x1259;
    pub const USR: u16 = 0x16ec;
    pub const LINKSYS: u16 = 0x1737;
    pub const GIGABYTE: u16 = 0x1458;
}

/// One row of `rtl8169_pci_tbl`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PciRow {
    /// Vendor and device.
    pub id: PciId,
    /// Subsystem device to match (`PCI_DEVICE_SUB`), or any.
    pub subdevice: Option<u16>,
    /// `driver_data`.
    pub quirks: Quirks,
}

const fn pci(vendor: u16, device: u16) -> PciRow {
    PciRow {
        id: PciId::new(vendor, device),
        subdevice: None,
        quirks: Quirks::NONE,
    }
}

/// Linux `rtl8169_pci_tbl`.
pub const PCI_ID_TABLE: &[PciRow] = &[
    pci(vendor::REALTEK, 0x2502),
    pci(vendor::REALTEK, 0x2600),
    pci(vendor::REALTEK, 0x8129),
    PciRow {
        id: PciId::new(vendor::REALTEK, 0x8136),
        subdevice: None,
        quirks: Quirks::NO_GBIT,
    },
    pci(vendor::REALTEK, 0x8161),
    pci(vendor::REALTEK, 0x8162),
    pci(vendor::REALTEK, 0x8167),
    pci(vendor::REALTEK, 0x8168),
    pci(vendor::NCUBE, 0x8168),
    pci(vendor::REALTEK, 0x8169),
    pci(vendor::DLINK, 0x4300),
    pci(vendor::DLINK, 0x4302),
    pci(vendor::AT, 0xc107),
    pci(vendor::USR, 0x0116),
    PciRow {
        id: PciId::new(vendor::LINKSYS, 0x1032),
        subdevice: Some(0x0024),
        quirks: Quirks::NONE,
    },
    PciRow {
        id: PciId::new(0x0001, 0x8168),
        subdevice: Some(0x2410),
        quirks: Quirks::NONE,
    },
    pci(vendor::REALTEK, 0x8125),
    pci(vendor::REALTEK, 0x8126),
    pci(vendor::REALTEK, 0x8127),
    pci(vendor::REALTEK, 0x3000),
    pci(vendor::REALTEK, 0x5000),
    pci(vendor::REALTEK, 0x0e10),
];

/// `pci_match_id()` over [`PCI_ID_TABLE`]: the quirks of a function the
/// driver binds, `None` if Linux would not bind it. `subsystem` is the
/// subsystem vendor/device pair (needed for the two subsystem-keyed rows).
#[must_use]
pub fn pci_quirks(id: PciId, subsystem: Option<PciId>) -> Option<Quirks> {
    PCI_ID_TABLE
        .iter()
        .find(|r| {
            r.id == id
                && match r.subdevice {
                    None => true,
                    Some(sd) => subsystem.is_some_and(|s| s.device == sd),
                }
        })
        .map(|r| r.quirks)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_rows_are_well_formed() {
        for r in CHIP_INFOS {
            assert_eq!(r.val & !r.mask, 0, "{}: val outside mask", r.name);
        }
        assert_eq!(CHIP_INFOS.len(), 54);
        assert_eq!(MacVersion::ALL.len(), 47);
        for w in MacVersion::ALL.windows(2) {
            assert!(w[0] < w[1]);
        }
    }

    #[test]
    fn chip_version_matches_rtl_init_one() {
        // RTL8168h: TxConfig 0x54100000 -> xid 0x541.
        match chip_version(0x541, true) {
            ChipLookup::Chip(c) => {
                assert_eq!(c.mac_version, V::V46);
                assert_eq!(c.fw_name, Some("rtl_nic/rtl8168h-2.fw"));
            }
            other => panic!("{other:?}"),
        }
        // 8107e: the same MAC with a 100 Mbit PHY.
        match chip_version(0x541, false) {
            ChipLookup::Chip(c) => assert_eq!((c.mac_version, c.name), (V::V48, "RTL8107e")),
            other => panic!("{other:?}"),
        }
        match chip_version(0x509, false) {
            ChipLookup::Chip(c) => assert_eq!(c.mac_version, V::V43),
            other => panic!("{other:?}"),
        }
        // 8125B.
        match chip_version(0x641, true) {
            ChipLookup::Chip(c) => assert_eq!(c.mac_version, V::V63),
            other => panic!("{other:?}"),
        }
        // 8169s: 0xfc8 mask; 0x008 -> VER_02 but 0x048 (bit 6) -> VER_03.
        assert!(
            matches!(chip_version(0x008, true), ChipLookup::Chip(c) if c.mac_version == V::V02)
        );
        assert!(
            matches!(chip_version(0x040, true), ChipLookup::Chip(c) if c.mac_version == V::V03)
        );
        assert_eq!(chip_version(0x048, true), ChipLookup::Unknown);
        // 8168c: a third nibble of 1 falls to the 0x7c8 row (VER_22).
        assert!(
            matches!(chip_version(0x3c1, true), ChipLookup::Chip(c) if c.mac_version == V::V22)
        );
        assert_eq!(chip_version(0x7c8, true), ChipLookup::Extended);
        assert_eq!(chip_version(0x7cf, true), ChipLookup::Unknown);
        assert_eq!(chip_version(0x000, true), ChipLookup::Unknown);
        assert_eq!(
            extended_chip_version(0).map(|c| c.mac_version),
            Some(V::V64)
        );
        assert_eq!(
            extended_chip_version(0x8000_0000).map(|c| c.mac_version),
            Some(V::V64)
        );
        assert_eq!(extended_chip_version(1), None);
    }

    #[test]
    fn predicates_follow_linux() {
        assert!(V::V61.is_8125() && !V::V52.is_8125());
        assert!(V::V34.is_8168evl_up() && !V::V39.is_8168evl_up() && !V::V61.is_8168evl_up());
        assert!(V::V52.is_8168evl_up());
        assert!(!V::V37.supports_eee() && V::V46.supports_eee() && V::V80.supports_eee());
        assert!(!V::V06.supports_csum_v2() && !V::V17.supports_csum_v2());
        assert!(V::V07.supports_csum_v2() && V::V18.supports_csum_v2());
        assert_eq!(V::V05.jumbo_max(true), 7146);
        assert_eq!(V::V17.jumbo_max(true), 4074);
        assert_eq!(V::V22.jumbo_max(true), 6122);
        assert_eq!(V::V46.jumbo_max(true), 9194);
        assert_eq!(V::V63.jumbo_max(true), 16362);
        assert_eq!(V::V63.jumbo_max(false), 0);
        assert_eq!(V::V28.dash_type(0), DashType::Dp);
        assert_eq!(V::V52.dash_type(0), DashType::Ep);
        assert_eq!(V::V66.dash_type(0), DashType::Bp25);
        assert_eq!(V::V80.dash_type(0x04), DashType::Bp25);
        assert_eq!(V::V80.dash_type(0x03), DashType::None);
        assert_eq!(V::V31.phy_access(), PhyAccess::Dp2);
        assert_eq!(V::V40.phy_access(), PhyAccess::GphyOcp);
        assert_eq!(V::V39.phy_access(), PhyAccess::Phyar);
        assert_eq!(V::V80.max_irq_vectors(), 32);
    }

    #[test]
    fn pci_table() {
        let realtek = |d| PciId::new(vendor::REALTEK, d);
        assert_eq!(pci_quirks(realtek(0x8168), None), Some(Quirks::NONE));
        assert_eq!(pci_quirks(realtek(0x8136), None), Some(Quirks::NO_GBIT));
        assert_eq!(pci_quirks(realtek(0x8125), None), Some(Quirks::NONE));
        assert_eq!(pci_quirks(PciId::new(vendor::LINKSYS, 0x1032), None), None);
        assert_eq!(
            pci_quirks(
                PciId::new(vendor::LINKSYS, 0x1032),
                Some(PciId::new(0x1737, 0x0024))
            ),
            Some(Quirks::NONE)
        );
        assert_eq!(pci_quirks(PciId::new(0x8086, 0x10d3), None), None);
        assert_eq!(PCI_ID_TABLE.len(), 22);
    }
}
