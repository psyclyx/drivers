//! Clause-45 MDIO manageable devices and the EEE registers (IEEE 802.3
//! clause 45.2; Linux `include/uapi/linux/mdio.h`), with Linux's names.
//! Device addresses are `u8`, register numbers `u16`, values `u16`.

/// `MDIO_MMD_PMAPMD`.
pub const MDIO_MMD_PMAPMD: u8 = 1;
/// WAN Interface Sublayer
pub const MDIO_MMD_WIS: u8 = 2;
/// Physical Coding Sublayer
pub const MDIO_MMD_PCS: u8 = 3;
/// PHY Extender Sublayer
pub const MDIO_MMD_PHYXS: u8 = 4;
/// DTE Extender Sublayer
pub const MDIO_MMD_DTEXS: u8 = 5;
/// Transmission Convergence
pub const MDIO_MMD_TC: u8 = 6;
/// Auto-Negotiation
pub const MDIO_MMD_AN: u8 = 7;
/// Separated PMA (1)
pub const MDIO_MMD_SEP_PMA1: u8 = 8;
/// Separated PMA (2)
pub const MDIO_MMD_SEP_PMA2: u8 = 9;
/// Separated PMA (3)
pub const MDIO_MMD_SEP_PMA3: u8 = 10;
/// Separated PMA (4)
pub const MDIO_MMD_SEP_PMA4: u8 = 11;
/// PHY Power Unit
pub const MDIO_MMD_POWER_UNIT: u8 = 13;
/// Clause 22 extension
pub const MDIO_MMD_C22EXT: u8 = 29;
/// Vendor specific 1
pub const MDIO_MMD_VEND1: u8 = 30;
/// Vendor specific 2
pub const MDIO_MMD_VEND2: u8 = 31;
/// EEE Capability register
pub const MDIO_PCS_EEE_ABLE: u16 = 20;
/// EEE Capability register 2
pub const MDIO_PCS_EEE_ABLE2: u16 = 21;
/// EEE wake error counter
pub const MDIO_PCS_EEE_WK_ERR: u16 = 22;
/// EEE advertisement
pub const MDIO_AN_EEE_ADV: u16 = 60;
/// EEE link partner ability
pub const MDIO_AN_EEE_LPABLE: u16 = 61;
/// EEE advertisement 2
pub const MDIO_AN_EEE_ADV2: u16 = 62;
/// EEE link partner ability 2
pub const MDIO_AN_EEE_LPABLE2: u16 = 63;
/// Advertise 100TX EEE cap
pub const MDIO_AN_EEE_ADV_100TX: u16 = 0x0002;
/// Advertise 1000T EEE cap
pub const MDIO_AN_EEE_ADV_1000T: u16 = 0x0004;
/// 100TX EEE cap
pub const MDIO_EEE_100TX: u16 = MDIO_AN_EEE_ADV_100TX;
/// 1000T EEE cap
pub const MDIO_EEE_1000T: u16 = MDIO_AN_EEE_ADV_1000T;
/// 10GT EEE cap
pub const MDIO_EEE_10GT: u16 = 0x0008;
/// 1000KX EEE cap
pub const MDIO_EEE_1000KX: u16 = 0x0010;
/// 10G KX4 EEE cap
pub const MDIO_EEE_10GKX4: u16 = 0x0020;
/// 10G KR EEE cap
pub const MDIO_EEE_10GKR: u16 = 0x0040;
/// 40G R fast wake
pub const MDIO_EEE_40GR_FW: u16 = 0x0100;
/// 40G R deep sleep
pub const MDIO_EEE_40GR_DS: u16 = 0x0200;
/// 100G R fast wake
pub const MDIO_EEE_100GR_FW: u16 = 0x1000;
/// 100G R deep sleep
pub const MDIO_EEE_100GR_DS: u16 = 0x2000;
/// 2.5GT EEE cap
pub const MDIO_EEE_2_5GT: u16 = 0x0001;
/// 5GT EEE cap
pub const MDIO_EEE_5GT: u16 = 0x0002;
/// `MDIO_AN_10GBT_CTRL` (32): the 2.5G/5G/10GBASE-T advertisement.
pub const MDIO_AN_10GBT_CTRL: u16 = 32;
/// `MDIO_AN_10GBT_STAT` (33): the 2.5G/5G/10GBASE-T partner status.
pub const MDIO_AN_10GBT_STAT: u16 = 33;
/// `MDIO_AN_10GBT_CTRL_ADV2_5G`: advertise 2.5GBASE-T.
pub const MDIO_AN_10GBT_CTRL_ADV2_5G: u16 = 0x0080;
/// `MDIO_AN_10GBT_CTRL_ADV5G`: advertise 5GBASE-T.
pub const MDIO_AN_10GBT_CTRL_ADV5G: u16 = 0x0100;
/// `MDIO_AN_10GBT_CTRL_ADV10G`: advertise 10GBASE-T.
pub const MDIO_AN_10GBT_CTRL_ADV10G: u16 = 0x1000;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn values_match_mdio_h() {
        assert_eq!((MDIO_MMD_PCS, MDIO_MMD_AN, MDIO_MMD_VEND2), (3, 7, 31));
        assert_eq!((MDIO_AN_EEE_ADV, MDIO_AN_EEE_LPABLE), (60, 61));
        assert_eq!(MDIO_EEE_100TX | MDIO_EEE_1000T, 0x6);
        assert_eq!(MDIO_EEE_2_5GT, 1);
    }
}
