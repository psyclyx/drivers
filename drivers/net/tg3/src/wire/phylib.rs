//! The decisions behind the 5785/57780's external PHYs, as pure
//! functions: which Linux phylib driver binds a PHY id
//! (`phy_bus_match()` over `drivers/net/phy/broadcom.c` and
//! `realtek/realtek_main.c`), what `tg3_mdio_init()` makes of the bound
//! driver (interface, `PHY_BRCM_*` flags, `TG3_PHYFLG_IS_FET`) and
//! `tg3_mdio_config_5785()` writes to the MAC, the generic clause-22
//! autonegotiation (`genphy_read_abilities()`, `genphy_config_advert()`,
//! `genphy_read_lpa()`, `phy_resolve_aneg_linkmode()`,
//! `genphy_read_status_fixed()`), and the MAC side of `tg3_adjust_link()`.
//!
//! The register sequences that use them are [`crate::phylib`].

use eth::mii::{
    ADVERTISE_10FULL, ADVERTISE_10HALF, ADVERTISE_100FULL, ADVERTISE_100HALF, ADVERTISE_PAUSE_ASYM,
    ADVERTISE_PAUSE_CAP, BMCR_FULLDPLX, BMCR_SPEED100, BMCR_SPEED1000, BMSR_10FULL, BMSR_10HALF,
    BMSR_100FULL, BMSR_100HALF, BMSR_ESTATEN, ESTATUS_1000_TFULL, ESTATUS_1000_THALF, LPA_10FULL,
    LPA_10HALF, LPA_100FULL, LPA_100HALF, LPA_1000FULL, LPA_1000HALF, LPA_PAUSE_ASYM,
    LPA_PAUSE_CAP,
};
use eth::{Duplex, Speed};
use hw::flags;

use crate::phy::Advertise;
use crate::regs::{mac_mode, mi, phycfg};

/// The PHY ids `tg3.h` and `include/linux/brcmphy.h` name (clause-22
/// `PHYSID1 << 16 | PHYSID2`, unlike [`crate::phy::id`]'s composition).
#[allow(missing_docs)]
pub mod id {
    pub const BCM50610: u32 = 0x0143_bd60;
    pub const BCM50610M: u32 = 0x0143_bd70;
    pub const BCMAC131: u32 = 0x0143_bc70;
    pub const BCM57780: u32 = 0x0362_5d90;
    /// `PHY_ID_RTL8211C` in `tg3.h`: the id of realtek's "RTL8211 Gigabit
    /// Ethernet" driver (the RTL8211C itself is `0x001cc913`).
    pub const RTL8211: u32 = 0x001c_c910;
    pub const RTL8211C: u32 = 0x001c_c913;
    pub const RTL8201CP: u32 = 0x0000_8201;
    /// `PHY_ID_RTL8201E` in `tg3.h`. No phylib driver carries this id, so
    /// `tg3_mdio_init()`'s case for it never matches a bound driver.
    pub const RTL8201E: u32 = 0x0000_8200;
    /// `PHY_ID_MATCH_MODEL`'s mask.
    pub const MODEL_MASK: u32 = 0xffff_fff0;
}

/// The phylib driver Linux binds to a PHY (`phy_bus_match()`): the
/// Broadcom ones by model (`PHY_ID_MATCH_MODEL`), the Realtek ones by
/// exact id, anything else the generic driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Driver {
    /// "Broadcom BCM50610".
    Bcm50610,
    /// "Broadcom BCM50610M".
    Bcm50610M,
    /// "Broadcom BCM57780" (the 57780's internal PHY).
    Bcm57780,
    /// "Broadcom BCMAC131" (a 10/100 FET).
    BcmAc131,
    /// "RTL8211 Gigabit Ethernet" (`rtl8211_config_aneg()`).
    Rtl8211,
    /// "RTL8211C Gigabit Ethernet" (`rtl8211c_config_init()`).
    Rtl8211C,
    /// "RTL8201CP Ethernet" (nothing beyond the generic driver).
    Rtl8201Cp,
    /// `genphy_driver`.
    Generic,
}

impl Driver {
    /// `phy_bus_match()` for `phy_id` among the drivers above.
    #[must_use]
    pub const fn bind(phy_id: u32) -> Self {
        match phy_id & id::MODEL_MASK {
            id::BCM50610 => return Self::Bcm50610,
            id::BCM50610M => return Self::Bcm50610M,
            id::BCM57780 => return Self::Bcm57780,
            id::BCMAC131 => return Self::BcmAc131,
            _ => {}
        }
        match phy_id {
            id::RTL8211 => Self::Rtl8211,
            id::RTL8211C => Self::Rtl8211C,
            id::RTL8201CP => Self::Rtl8201Cp,
            _ => Self::Generic,
        }
    }

    /// The driver's `phy_id` and `phy_id_mask`.
    #[must_use]
    pub const fn id_mask(self) -> (u32, u32) {
        match self {
            Self::Bcm50610 => (id::BCM50610, id::MODEL_MASK),
            Self::Bcm50610M => (id::BCM50610M, id::MODEL_MASK),
            Self::Bcm57780 => (id::BCM57780, id::MODEL_MASK),
            Self::BcmAc131 => (id::BCMAC131, id::MODEL_MASK),
            Self::Rtl8211 => (id::RTL8211, u32::MAX),
            Self::Rtl8211C => (id::RTL8211C, u32::MAX),
            Self::Rtl8201Cp => (id::RTL8201CP, u32::MAX),
            Self::Generic => (u32::MAX, u32::MAX),
        }
    }

    /// One of `bcm54xx_config_init()`'s parts (BCM50610, BCM50610M, BCM57780).
    #[must_use]
    pub const fn is_bcm54xx(self) -> bool {
        matches!(self, Self::Bcm50610 | Self::Bcm50610M | Self::Bcm57780)
    }
}

/// The MAC-PHY interface (`phy_interface_t`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Interface {
    /// `PHY_INTERFACE_MODE_MII`.
    Mii,
    /// `PHY_INTERFACE_MODE_GMII` (phylib's default for a new device).
    Gmii,
    /// `PHY_INTERFACE_MODE_RGMII`.
    Rgmii,
}

flags! {
    /// `PHY_BRCM_*` (`phydev->dev_flags`).
    pub struct BrcmFlags(u8) {
        /// `PHY_BRCM_AUTO_PWRDWN_ENABLE`.
        AUTO_PWRDWN_ENABLE = 0, "PHY_BRCM_AUTO_PWRDWN_ENABLE";
        /// `PHY_BRCM_RX_REFCLK_UNUSED`.
        RX_REFCLK_UNUSED = 1, "PHY_BRCM_RX_REFCLK_UNUSED";
        /// `PHY_BRCM_CLEAR_RGMII_MODE`.
        CLEAR_RGMII_MODE = 2, "PHY_BRCM_CLEAR_RGMII_MODE";
        /// `PHY_BRCM_DIS_TXCRXC_NOENRGY`.
        DIS_TXCRXC_NOENRGY = 3, "PHY_BRCM_DIS_TXCRXC_NOENRGY";
    }
}

/// What `tg3_mdio_init()` decides from the bound driver, and the LED
/// modes `tg3_mdio_config_5785()` gives `MAC_PHYCFG2`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attach {
    /// `phydev->interface`.
    pub interface: Interface,
    /// `phydev->dev_flags`.
    pub flags: BrcmFlags,
    /// `TG3_PHYFLG_IS_FET`.
    pub is_fet: bool,
    /// `MAC_PHYCFG2_*_LED_MODES`; `None`: `tg3_mdio_config_5785()` writes nothing.
    pub led_modes: Option<u32>,
}

/// `tg3_mdio_init()`'s switch on `phydev->drv->phy_id & phy_id_mask`.
#[must_use]
pub const fn attach(drv: Driver) -> Attach {
    let (pid, mask) = drv.id_mask();
    let b = BrcmFlags::NONE;
    let (interface, flags, is_fet) = match pid & mask {
        id::BCM57780 => (
            Interface::Gmii,
            b.with(BrcmFlags::AUTO_PWRDWN_ENABLE),
            false,
        ),
        id::BCM50610 | id::BCM50610M => (
            Interface::Rgmii,
            b.with(BrcmFlags::CLEAR_RGMII_MODE)
                .with(BrcmFlags::RX_REFCLK_UNUSED)
                .with(BrcmFlags::DIS_TXCRXC_NOENRGY)
                .with(BrcmFlags::AUTO_PWRDWN_ENABLE),
            false,
        ),
        id::RTL8211 => (Interface::Rgmii, b, false),
        id::RTL8201E | id::BCMAC131 => {
            (Interface::Mii, b.with(BrcmFlags::AUTO_PWRDWN_ENABLE), true)
        }
        _ => (Interface::Gmii, b, false),
    };
    let led_modes = match pid & mask {
        id::BCM50610 | id::BCM50610M => Some(phycfg::CFG2_50610_LED_MODES),
        id::BCMAC131 => Some(phycfg::CFG2_AC131_LED_MODES),
        id::RTL8211 => Some(phycfg::CFG2_RTL8211C_LED_MODES),
        id::RTL8201E => Some(phycfg::CFG2_RTL8201E_LED_MODES),
        _ => None,
    };
    Attach {
        interface,
        flags,
        is_fet,
        led_modes,
    }
}

/// `tg3_phy_init()`'s mask: gigabit on a GMII/RGMII PHY unless the board
/// is 10/100-only, else 100 Mb/s at most.
#[must_use]
pub const fn max_gigabit(iface: Interface, ten_100_only: bool) -> bool {
    matches!(iface, Interface::Gmii | Interface::Rgmii) && !ten_100_only
}

/// The in-band status straps the bootcode leaves in
/// `NIC_SRAM_DATA_CFG_4` (`TG3_FLAG_RGMII_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rgmii {
    /// `TG3_FLAG_RGMII_INBAND_DISABLE`.
    pub inband_disable: bool,
    /// `TG3_FLAG_RGMII_EXT_IBND_RX_EN`.
    pub ext_ibnd_rx: bool,
    /// `TG3_FLAG_RGMII_EXT_IBND_TX_EN`.
    pub ext_ibnd_tx: bool,
}

/// The registers `tg3_mdio_config_5785()` writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Config5785 {
    /// `MAC_PHYCFG2`.
    pub phycfg2: u32,
    /// `MAC_PHYCFG1`.
    pub phycfg1: u32,
    /// `MAC_EXT_RGMII_MODE` (RGMII only).
    pub ext_rgmii: Option<u32>,
}

/// `tg3_mdio_config_5785()` from the LED modes, the interface, the
/// straps and the current `MAC_PHYCFG1`/`MAC_EXT_RGMII_MODE`.
#[must_use]
pub const fn config_5785(
    led: u32,
    iface: Interface,
    r: Rgmii,
    phycfg1: u32,
    ext_rgmii: u32,
) -> Config5785 {
    #[allow(clippy::wildcard_imports)]
    use phycfg::*;
    if !matches!(iface, Interface::Rgmii) {
        let v = (phycfg1 & !(CFG1_RGMII_INT | CFG1_RXCLK_TO_MASK | CFG1_TXCLK_TO_MASK))
            | CFG1_RXCLK_TIMEOUT
            | CFG1_TXCLK_TIMEOUT;
        return Config5785 {
            phycfg2: led,
            phycfg1: v,
            ext_rgmii: None,
        };
    }
    let mut cfg2 = led;
    if !r.inband_disable {
        cfg2 |= CFG2_EMODE_MASK_MASK
            | CFG2_FMODE_MASK_MASK
            | CFG2_GMODE_MASK_MASK
            | CFG2_ACT_MASK_MASK
            | CFG2_QUAL_MASK_MASK
            | CFG2_INBAND_ENABLE;
    }
    let mut v1 = phycfg1
        & !(CFG1_RXCLK_TO_MASK
            | CFG1_TXCLK_TO_MASK
            | CFG1_RGMII_EXT_RX_DEC
            | CFG1_RGMII_SND_STAT_EN);
    if !r.inband_disable {
        if r.ext_ibnd_rx {
            v1 |= CFG1_RGMII_EXT_RX_DEC;
        }
        if r.ext_ibnd_tx {
            v1 |= CFG1_RGMII_SND_STAT_EN;
        }
    }
    v1 |= CFG1_RXCLK_TIMEOUT | CFG1_TXCLK_TIMEOUT | CFG1_RGMII_INT | CFG1_TXC_DRV;
    let mut m = ext_rgmii
        & !(RGMII_RX_INT_B
            | RGMII_RX_QUALITY
            | RGMII_RX_ACTIVITY
            | RGMII_RX_ENG_DET
            | RGMII_TX_ENABLE
            | RGMII_TX_LOWPWR
            | RGMII_TX_RESET);
    if !r.inband_disable {
        if r.ext_ibnd_rx {
            m |= RGMII_RX_INT_B | RGMII_RX_QUALITY | RGMII_RX_ACTIVITY | RGMII_RX_ENG_DET;
        }
        if r.ext_ibnd_tx {
            m |= RGMII_TX_ENABLE | RGMII_TX_LOWPWR | RGMII_TX_RESET;
        }
    }
    Config5785 {
        phycfg2: cfg2,
        phycfg1: v1,
        ext_rgmii: Some(m),
    }
}

/// `genphy_read_abilities()` for a copper PHY: the modes in `BMSR`, and
/// the gigabit ones in `MII_ESTATUS` when `BMSR_ESTATEN` says it exists.
#[must_use]
pub const fn abilities(bmsr: u16, estatus: u16) -> Advertise {
    let mut a = Advertise::NONE;
    if bmsr & BMSR_10HALF != 0 {
        a = a.with(Advertise::HALF_10);
    }
    if bmsr & BMSR_10FULL != 0 {
        a = a.with(Advertise::FULL_10);
    }
    if bmsr & BMSR_100HALF != 0 {
        a = a.with(Advertise::HALF_100);
    }
    if bmsr & BMSR_100FULL != 0 {
        a = a.with(Advertise::FULL_100);
    }
    if bmsr & BMSR_ESTATEN != 0 {
        if estatus & ESTATUS_1000_THALF != 0 {
            a = a.with(Advertise::HALF_1000);
        }
        if estatus & ESTATUS_1000_TFULL != 0 {
            a = a.with(Advertise::FULL_1000);
        }
    }
    a
}

/// `phy_set_max_speed()`: drop the gigabit modes unless `gigabit`.
#[must_use]
pub const fn cap_speed(a: Advertise, gigabit: bool) -> Advertise {
    if gigabit {
        a
    } else {
        a.without(Advertise::HALF_1000)
            .without(Advertise::FULL_1000)
    }
}

/// The partner's modes (`mii_lpa_mod_linkmode_lpa_t()` and
/// `mii_stat1000_mod_linkmode_lpa_t()`).
#[must_use]
pub const fn partner(lpa: u16, stat1000: u16) -> Advertise {
    let mut a = Advertise::NONE;
    if lpa & LPA_10HALF != 0 {
        a = a.with(Advertise::HALF_10);
    }
    if lpa & LPA_10FULL != 0 {
        a = a.with(Advertise::FULL_10);
    }
    if lpa & LPA_100HALF != 0 {
        a = a.with(Advertise::HALF_100);
    }
    if lpa & LPA_100FULL != 0 {
        a = a.with(Advertise::FULL_100);
    }
    if stat1000 & LPA_1000HALF != 0 {
        a = a.with(Advertise::HALF_1000);
    }
    if stat1000 & LPA_1000FULL != 0 {
        a = a.with(Advertise::FULL_1000);
    }
    a
}

/// `phy_resolve_aneg_linkmode()`'s speed and duplex: the fastest mode
/// both sides advertise, full duplex before half (`phy_caps`'s order).
#[must_use]
pub const fn resolve(ours: Advertise, theirs: Advertise) -> Option<(Speed, Duplex)> {
    let c = Advertise(ours.0 & theirs.0);
    Some(if c.contains(Advertise::FULL_1000) {
        (Speed::M1000, Duplex::Full)
    } else if c.contains(Advertise::HALF_1000) {
        (Speed::M1000, Duplex::Half)
    } else if c.contains(Advertise::FULL_100) {
        (Speed::M100, Duplex::Full)
    } else if c.contains(Advertise::HALF_100) {
        (Speed::M100, Duplex::Half)
    } else if c.contains(Advertise::FULL_10) {
        (Speed::M10, Duplex::Full)
    } else if c.contains(Advertise::HALF_10) {
        (Speed::M10, Duplex::Half)
    } else {
        return None;
    })
}

/// `phy_resolve_aneg_pause()`: on a full-duplex link the partner's PAUSE
/// and asymmetric-PAUSE bits, as `LPA_PAUSE_*` (`tg3_adjust_link()`'s
/// `rmt_adv`).
#[must_use]
pub const fn partner_pause(lpa: u16, duplex: Duplex) -> u16 {
    if matches!(duplex, Duplex::Full) {
        lpa & (LPA_PAUSE_CAP | LPA_PAUSE_ASYM)
    } else {
        0
    }
}

/// `genphy_read_status_fixed()`.
#[must_use]
pub const fn fixed(bmcr: u16) -> (Speed, Duplex) {
    let d = if bmcr & BMCR_FULLDPLX != 0 {
        Duplex::Full
    } else {
        Duplex::Half
    };
    let s = if bmcr & BMCR_SPEED1000 != 0 {
        Speed::M1000
    } else if bmcr & BMCR_SPEED100 != 0 {
        Speed::M100
    } else {
        Speed::M10
    };
    (s, d)
}

/// `mii_bmcr_encode_fixed()`.
#[must_use]
pub const fn bmcr_fixed(speed: Speed, duplex: Duplex) -> u16 {
    let mut v = match speed {
        Speed::M10 => 0,
        Speed::M100 => BMCR_SPEED100,
        _ => BMCR_SPEED1000,
    };
    if matches!(duplex, Duplex::Full) {
        v |= BMCR_FULLDPLX;
    }
    v
}

/// `linkmode_adv_to_mii_adv_t()` of the advertised modes and PAUSE bits
/// (the `ADVERTISE_ALL | ADVERTISE_PAUSE_*` field `genphy_config_advert()`
/// modifies).
#[must_use]
pub const fn mii_adv(a: Advertise, pause: u16) -> u16 {
    let mut v = pause & (ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM);
    if a.contains(Advertise::HALF_10) {
        v |= ADVERTISE_10HALF;
    }
    if a.contains(Advertise::FULL_10) {
        v |= ADVERTISE_10FULL;
    }
    if a.contains(Advertise::HALF_100) {
        v |= ADVERTISE_100HALF;
    }
    if a.contains(Advertise::FULL_100) {
        v |= ADVERTISE_100FULL;
    }
    v
}

/// What phylib reports to `tg3_adjust_link()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyStatus {
    /// `phydev->link`.
    pub link: bool,
    /// `phydev->speed` (`None`: `SPEED_UNKNOWN`).
    pub speed: Option<Speed>,
    /// `phydev->duplex`.
    pub duplex: Option<Duplex>,
    /// `LPA_PAUSE_CAP | LPA_PAUSE_ASYM` from `phydev->pause`/`asym_pause`.
    pub rmt_pause: u16,
}

/// `tg3_adjust_link()`'s `MAC_MODE`: the port mode and duplex for the
/// link (MII at 10/100, GMII at gigabit or an unknown speed except on the
/// 5785, GMII with the link down).
#[must_use]
pub const fn adjust_mac_mode(mac_mode: u32, st: &PhyStatus, is_5785: bool) -> u32 {
    let mut m = mac_mode & !(mac_mode::PORT_MODE_MASK | mac_mode::HALF_DUPLEX);
    if st.link {
        m |= match st.speed {
            Some(Speed::M10 | Speed::M100) => mac_mode::PORT_MODE_MII,
            Some(Speed::M1000) => mac_mode::PORT_MODE_GMII,
            _ if !is_5785 => mac_mode::PORT_MODE_GMII,
            _ => mac_mode::PORT_MODE_MII,
        };
        if matches!(st.duplex, Some(Duplex::Half)) {
            m |= mac_mode::HALF_DUPLEX;
        }
    } else {
        m |= mac_mode::PORT_MODE_GMII;
    }
    m
}

/// `tg3_adjust_link()`'s `MAC_MI_STAT` on a 5785.
#[must_use]
pub const fn mi_stat_5785(speed: Option<Speed>) -> u32 {
    if matches!(speed, Some(Speed::M10)) {
        mi::STAT_10MBPS_MODE | mi::STAT_LNKSTAT_ATTN_ENAB
    } else {
        mi::STAT_LNKSTAT_ATTN_ENAB
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn tg3_mdio_init_cases() {
        let a = attach(Driver::bind(0x0143_bd73));
        assert_eq!(a.interface, Interface::Rgmii);
        assert!(a.flags.contains(BrcmFlags::CLEAR_RGMII_MODE));
        assert_eq!(a.led_modes, Some(phycfg::CFG2_50610_LED_MODES));
        let a = attach(Driver::bind(id::BCMAC131 | 2));
        assert!(a.is_fet && a.interface == Interface::Mii);
        let a = attach(Driver::bind(id::BCM57780 | 1));
        assert_eq!(a.interface, Interface::Gmii);
        assert_eq!(a.led_modes, None);
        assert!(a.flags.contains(BrcmFlags::AUTO_PWRDWN_ENABLE));
        // The RTL8211C binds its own driver, which tg3's switch does not name.
        assert_eq!(Driver::bind(id::RTL8211C), Driver::Rtl8211C);
        assert_eq!(attach(Driver::Rtl8211C).interface, Interface::Gmii);
        assert_eq!(attach(Driver::Rtl8211).interface, Interface::Rgmii);
        // No driver carries PHY_ID_RTL8201E.
        assert_eq!(Driver::bind(id::RTL8201E), Driver::Generic);
        assert!(!attach(Driver::Generic).is_fet);
    }

    #[test]
    fn resolution_examples() {
        let all = Advertise(0x3f);
        assert_eq!(resolve(all, all), Some((Speed::M1000, Duplex::Full)));
        let fe = cap_speed(all, false);
        assert_eq!(resolve(fe, all), Some((Speed::M100, Duplex::Full)));
        assert_eq!(resolve(Advertise::HALF_10, Advertise::FULL_10), None);
        assert_eq!(fixed(BMCR_SPEED100), (Speed::M100, Duplex::Half));
        assert_eq!(
            fixed(bmcr_fixed(Speed::M10, Duplex::Full)),
            (Speed::M10, Duplex::Full)
        );
    }

    #[test]
    fn config_5785_examples() {
        // MII: only the LED modes and the clock timeouts.
        let c = config_5785(1, Interface::Mii, Rgmii::default(), u32::MAX, 0);
        assert_eq!(c.phycfg2, 1);
        assert_eq!(c.ext_rgmii, None);
        assert_eq!(c.phycfg1 & phycfg::CFG1_RGMII_INT, 0);
        // RGMII with in-band status on and both extensions.
        let r = Rgmii {
            inband_disable: false,
            ext_ibnd_rx: true,
            ext_ibnd_tx: true,
        };
        let c = config_5785(0, Interface::Rgmii, r, 0, 0);
        assert_ne!(c.phycfg2 & phycfg::CFG2_INBAND_ENABLE, 0);
        assert_eq!(c.ext_rgmii, Some(0x0f07));
    }

    fn adv() -> impl Strategy<Value = Advertise> {
        (0u8..64).prop_map(Advertise)
    }

    proptest! {
        /// The resolved mode is one both sides advertise, and no common
        /// mode beats it.
        #[test]
        fn resolve_picks_the_best_common_mode(a in adv(), b in adv()) {
            let order = [
                (Advertise::FULL_1000, Speed::M1000, Duplex::Full),
                (Advertise::HALF_1000, Speed::M1000, Duplex::Half),
                (Advertise::FULL_100, Speed::M100, Duplex::Full),
                (Advertise::HALF_100, Speed::M100, Duplex::Half),
                (Advertise::FULL_10, Speed::M10, Duplex::Full),
                (Advertise::HALF_10, Speed::M10, Duplex::Half),
            ];
            let best = order.iter().find(|(m, _, _)| a.contains(*m) && b.contains(*m));
            prop_assert_eq!(resolve(a, b), best.map(|(_, s, d)| (*s, *d)));
        }

        /// The advertisement and the partner decode agree on the shared bits.
        #[test]
        fn advertisement_round_trips(a in adv(), pause in 0u16..4) {
            let p = ((pause & 1) * ADVERTISE_PAUSE_CAP) | ((pause >> 1) * ADVERTISE_PAUSE_ASYM);
            let lpa = mii_adv(a, p);
            prop_assert_eq!(partner(lpa, a.ctrl1000() << 2), a);
            prop_assert_eq!(partner_pause(lpa, Duplex::Full), p);
        }

        /// Binding is stable under the Broadcom revision nibble.
        #[test]
        fn broadcom_binding_ignores_the_revision(rev in 0u32..16) {
            for m in [id::BCM50610, id::BCM50610M, id::BCM57780, id::BCMAC131] {
                prop_assert_eq!(Driver::bind(m | rev).id_mask().0, m);
            }
        }
    }
}
