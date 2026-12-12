//! The copper PHY: MDIO through `MAC_MI_COM` (`__tg3_readphy()`,
//! `__tg3_writephy()`) under the APE's PHY lock, the Broadcom shadow and
//! DSP registers (`tg3_phy_auxctl_*()`, `tg3_phydsp_*()`,
//! `tg3_phy_shdw_write()`, clause 45 over clause 22), the reset and its
//! per-family fix-ups (`tg3_phy_reset()`), autonegotiation
//! (`tg3_phy_autoneg_cfg()`, `tg3_phy_copper_begin()`), EEE
//! (`tg3_setup_eee()`, `tg3_phy_eee_adjust()`, `tg3_phy_eee_enable()`)
//! and the link decision of `tg3_setup_copper_phy()`.
//!
//! SerDes PHYs (`tg3_setup_fiber_phy()`, `tg3_setup_fiber_mii_phy()`)
//! are not implemented: probing one is `Unsupported::Serdes`.

use eth::mii::{
    ADVERTISE_10FULL, ADVERTISE_10HALF, ADVERTISE_100FULL, ADVERTISE_100HALF, ADVERTISE_1000FULL,
    ADVERTISE_1000HALF, ADVERTISE_ALL, ADVERTISE_CSMA, ADVERTISE_PAUSE_ASYM, ADVERTISE_PAUSE_CAP,
    BMCR_ANENABLE, BMCR_ANRESTART, BMCR_FULLDPLX, BMCR_LOOPBACK, BMCR_RESET, BMCR_SPEED100,
    BMCR_SPEED1000, BMSR_LSTATUS, CTL1000_AS_MASTER, CTL1000_ENABLE_MASTER, MII_ADVERTISE,
    MII_BMCR, MII_BMSR, MII_CTRL1000,
};
use eth::mmd::{MDIO_AN_EEE_ADV, MDIO_EEE_100TX, MDIO_EEE_1000T, MDIO_MMD_AN};
use eth::pause::{self, FcMode};
use eth::{Duplex, Speed};
use hw::{Diag, Mmio, Sleep, flags, wait};

use crate::ape::{self, Ape, Lock};
use crate::chip::{Asic, Chip, ChipRevId, Class};
use crate::ctx::Hw;
use crate::error::{Error, Result, Wait};
use crate::regs::{GRC_MISC_CFG, grc_misc_cfg};
use crate::regs::{
    MAC_MI_COM, MAC_MI_MODE, MI_COM_CMD_READ, MI_COM_CMD_WRITE, MiCom, TG3_CPMU_CTRL,
    TG3_CPMU_EEE_CTRL, TG3_CPMU_EEE_DBTMR1, TG3_CPMU_EEE_DBTMR2, TG3_CPMU_EEE_LNKIDL_CTRL,
    TG3_CPMU_EEE_MODE, TG3_CPMU_LSPD_1000MB_CLK, cpmu, mi,
};

/// `TG3_PHY_ID_*` (the driver's composition, [`compose_id`], masked by
/// `TG3_PHY_ID_MASK`).
#[allow(missing_docs)]
pub mod id {
    pub const MASK: u32 = 0xffff_fff0;
    pub const BCM5400: u32 = 0x6000_8040;
    pub const BCM5401: u32 = 0x6000_8050;
    pub const BCM5411: u32 = 0x6000_8070;
    pub const BCM5701: u32 = 0x6000_8110;
    pub const BCM5703: u32 = 0x6000_8160;
    pub const BCM5704: u32 = 0x6000_8190;
    pub const BCM5705: u32 = 0x6000_81a0;
    pub const BCM5750: u32 = 0x6000_8180;
    pub const BCM5752: u32 = 0x6000_8100;
    pub const BCM5714: u32 = 0x6000_8340;
    pub const BCM5780: u32 = 0x6000_8350;
    pub const BCM5755: u32 = 0xbc05_0cc0;
    pub const BCM5787: u32 = 0xbc05_0ce0;
    pub const BCM5756: u32 = 0xbc05_0ed0;
    pub const BCM5784: u32 = 0xbc05_0fa0;
    pub const BCM5761: u32 = 0xbc05_0fd0;
    pub const BCM5718C: u32 = 0x5c0d_8a00;
    pub const BCM5718S: u32 = 0xbc05_0ff0;
    pub const BCM57765: u32 = 0x5c0d_8a40;
    pub const BCM5719C: u32 = 0x5c0d_8a20;
    pub const BCM5720C: u32 = 0x5c0d_8b60;
    pub const BCM5762: u32 = 0x8580_3780;
    pub const BCM5906: u32 = 0xdc00_ac40;
    pub const BCM8002: u32 = 0x6001_0140;
    pub const INVALID: u32 = 0xffff_ffff;
    /// `TG3_PHY_ID_REV_MASK`.
    pub const REV_MASK: u32 = 0x0000_000f;
    /// `TG3_PHY_REV_BCM5401_B0`.
    pub const REV_BCM5401_B0: u32 = 0x1;
    /// `TG3_KNOWN_PHY_ID()`.
    pub const KNOWN: &[u32] = &[
        BCM5400, BCM5401, BCM5411, BCM5701, BCM5703, BCM5704, BCM5705, BCM5750, BCM5752, BCM5714,
        BCM5780, BCM5787, BCM5755, BCM5756, BCM5906, BCM5761, BCM5718C, BCM5718S, BCM57765,
        BCM5719C, BCM5720C, BCM5762, BCM8002,
    ];
}

/// The Broadcom PHY registers (`MII_TG3_*`) and their bits.
#[allow(missing_docs)]
pub mod reg {
    pub const MII_TG3_MMD_CTRL: u8 = 0x0d;
    pub const MII_TG3_MMD_CTRL_DATA_NOINC: u16 = 0x4000;
    pub const MII_TG3_MMD_ADDRESS: u8 = 0x0e;
    pub const MII_TG3_EXT_CTRL: u8 = 0x10;
    pub const MII_TG3_EXT_CTRL_FIFO_ELASTIC: u16 = 0x0001;
    pub const MII_TG3_EXT_CTRL_LNK3_LED_MODE: u16 = 0x0002;
    pub const MII_TG3_EXT_STAT: u8 = 0x11;
    pub const MII_TG3_EXT_STAT_MDIX: u16 = 0x2000;
    pub const MII_TG3_RXR_COUNTERS: u8 = 0x14;
    pub const MII_TG3_DSP_RW_PORT: u8 = 0x15;
    pub const MII_TG3_DSP_CONTROL: u8 = 0x16;
    pub const MII_TG3_DSP_ADDRESS: u8 = 0x17;
    pub const MII_TG3_DSP_TAP26: u16 = 0x001a;
    pub const MII_TG3_DSP_TAP26_ALNOKO: u16 = 0x0001;
    pub const MII_TG3_DSP_TAP26_RMRXSTO: u16 = 0x0002;
    pub const MII_TG3_DSP_TAP26_OPCSINPT: u16 = 0x0004;
    pub const MII_TG3_DSP_CH34TP2: u16 = 0x4022;
    pub const MII_TG3_DSP_CH34TP2_HIBW01: u16 = 0x01ff;
    pub const MII_TG3_DSP_EXP8: u16 = 0x0f08;
    pub const MII_TG3_DSP_EXP8_REJ2MHZ: u16 = 0x0001;
    pub const MII_TG3_DSP_EXP8_AEDW: u16 = 0x0200;
    pub const MII_TG3_AUX_CTRL: u8 = 0x18;
    pub const MII_TG3_AUXCTL_SHDWSEL_AUXCTL: u16 = 0x0000;
    pub const MII_TG3_AUXCTL_ACTL_TX_6DB: u16 = 0x0400;
    pub const MII_TG3_AUXCTL_ACTL_SMDSP_ENA: u16 = 0x0800;
    pub const MII_TG3_AUXCTL_ACTL_EXTPKTLEN: u16 = 0x4000;
    pub const MII_TG3_AUXCTL_SHDWSEL_PWRCTL: u16 = 0x0002;
    pub const MII_TG3_AUXCTL_SHDWSEL_MISCTEST: u16 = 0x0004;
    pub const MII_TG3_AUXCTL_SHDWSEL_MISC: u16 = 0x0007;
    pub const MII_TG3_AUXCTL_MISC_WIRESPD_EN: u16 = 0x0010;
    pub const MII_TG3_AUXCTL_MISC_FORCE_AMDIX: u16 = 0x0200;
    pub const MII_TG3_AUXCTL_MISC_RDSEL_SHIFT: u16 = 12;
    pub const MII_TG3_AUXCTL_MISC_WREN: u16 = 0x8000;
    pub const MII_TG3_AUX_STAT: u8 = 0x19;
    pub const MII_TG3_AUX_STAT_SPDMASK: u16 = 0x0700;
    pub const MII_TG3_AUX_STAT_100: u16 = 0x0008;
    pub const MII_TG3_AUX_STAT_FULL: u16 = 0x0001;
    pub const MII_TG3_ISTAT: u8 = 0x1a;
    pub const MII_TG3_IMASK: u8 = 0x1b;
    pub const MII_TG3_INT_LINKCHG: u16 = 0x0002;
    pub const MII_TG3_MISC_SHDW: u8 = 0x1c;
    pub const MII_TG3_MISC_SHDW_WREN: u16 = 0x8000;
    pub const MII_TG3_MISC_SHDW_APD_WKTM_84MS: u16 = 0x0001;
    pub const MII_TG3_MISC_SHDW_APD_ENABLE: u16 = 0x0020;
    pub const MII_TG3_MISC_SHDW_APD_SEL: u16 = 0x2800;
    pub const MII_TG3_MISC_SHDW_SCR5_C125OE: u16 = 0x0001;
    pub const MII_TG3_MISC_SHDW_SCR5_DLLAPD: u16 = 0x0002;
    pub const MII_TG3_MISC_SHDW_SCR5_SDTL: u16 = 0x0004;
    pub const MII_TG3_MISC_SHDW_SCR5_DLPTLM: u16 = 0x0008;
    pub const MII_TG3_MISC_SHDW_SCR5_LPED: u16 = 0x0010;
    pub const MII_TG3_MISC_SHDW_SCR5_SEL: u16 = 0x1400;
    pub const MII_TG3_TEST1: u8 = 0x1e;
    pub const MII_TG3_TEST1_TRIM_EN: u16 = 0x0010;
    pub const MII_TG3_TEST1_CRC_EN: u16 = 0x8000;
    pub const MII_TG3_FET_TEST: u8 = 0x1f;
    pub const MII_TG3_FET_PTEST: u8 = 0x17;
    pub const MII_TG3_FET_GEN_STAT: u8 = 0x1c;
    pub const MII_TG3_FET_GEN_STAT_MDIXSTAT: u16 = 0x2000;
    pub const MII_TG3_FET_SHADOW_EN: u16 = 0x0080;
    pub const MII_TG3_FET_SHDW_MISCCTRL: u8 = 0x10;
    pub const MII_TG3_FET_SHDW_MISCCTRL_MDIX: u16 = 0x4000;
    pub const MII_TG3_FET_SHDW_AUXSTAT2: u8 = 0x1b;
    pub const MII_TG3_FET_SHDW_AUXSTAT2_APD: u16 = 0x0020;
}

use reg::{
    MII_TG3_AUX_CTRL, MII_TG3_AUX_STAT_100, MII_TG3_AUX_STAT_FULL, MII_TG3_AUX_STAT_SPDMASK,
    MII_TG3_AUXCTL_ACTL_EXTPKTLEN, MII_TG3_AUXCTL_ACTL_SMDSP_ENA, MII_TG3_AUXCTL_ACTL_TX_6DB,
    MII_TG3_AUXCTL_MISC_FORCE_AMDIX, MII_TG3_AUXCTL_MISC_RDSEL_SHIFT,
    MII_TG3_AUXCTL_MISC_WIRESPD_EN, MII_TG3_AUXCTL_MISC_WREN, MII_TG3_AUXCTL_SHDWSEL_AUXCTL,
    MII_TG3_AUXCTL_SHDWSEL_MISC, MII_TG3_DSP_ADDRESS, MII_TG3_DSP_CH34TP2,
    MII_TG3_DSP_CH34TP2_HIBW01, MII_TG3_DSP_CONTROL, MII_TG3_DSP_EXP8, MII_TG3_DSP_EXP8_AEDW,
    MII_TG3_DSP_EXP8_REJ2MHZ, MII_TG3_DSP_RW_PORT, MII_TG3_DSP_TAP26, MII_TG3_DSP_TAP26_ALNOKO,
    MII_TG3_DSP_TAP26_OPCSINPT, MII_TG3_DSP_TAP26_RMRXSTO, MII_TG3_EXT_CTRL,
    MII_TG3_EXT_CTRL_FIFO_ELASTIC, MII_TG3_FET_PTEST, MII_TG3_FET_SHADOW_EN,
    MII_TG3_FET_SHDW_AUXSTAT2, MII_TG3_FET_SHDW_AUXSTAT2_APD, MII_TG3_FET_SHDW_MISCCTRL,
    MII_TG3_FET_SHDW_MISCCTRL_MDIX, MII_TG3_FET_TEST, MII_TG3_MISC_SHDW,
    MII_TG3_MISC_SHDW_APD_ENABLE, MII_TG3_MISC_SHDW_APD_SEL, MII_TG3_MISC_SHDW_APD_WKTM_84MS,
    MII_TG3_MISC_SHDW_SCR5_C125OE, MII_TG3_MISC_SHDW_SCR5_DLLAPD, MII_TG3_MISC_SHDW_SCR5_DLPTLM,
    MII_TG3_MISC_SHDW_SCR5_LPED, MII_TG3_MISC_SHDW_SCR5_SDTL, MII_TG3_MISC_SHDW_SCR5_SEL,
    MII_TG3_MISC_SHDW_WREN, MII_TG3_MMD_ADDRESS, MII_TG3_MMD_CTRL, MII_TG3_MMD_CTRL_DATA_NOINC,
    MII_TG3_TEST1, MII_TG3_TEST1_TRIM_EN,
};

/// How `tg3_phy_write_and_check_testpat()` failed.
enum TestPat {
    /// A DSP macro hung: reset the PHY before the next try.
    Reset,
    /// The pattern came back wrong.
    Mismatch,
    /// The device left.
    Gone,
}

flags! {
    /// `TG3_PHYFLG_*`, bit-compatible with Linux.
    pub struct PhyFlags(u32) {
        /// `TG3_PHYFLG_IS_LOW_POWER`.
        IS_LOW_POWER = 0, "TG3_PHYFLG_IS_LOW_POWER";
        /// `TG3_PHYFLG_USE_MI_INTERRUPT`.
        USE_MI_INTERRUPT = 2, "TG3_PHYFLG_USE_MI_INTERRUPT";
        /// `TG3_PHYFLG_USER_CONFIGURED`.
        USER_CONFIGURED = 3, "TG3_PHYFLG_USER_CONFIGURED";
        /// `TG3_PHYFLG_PHY_SERDES`.
        PHY_SERDES = 4, "TG3_PHYFLG_PHY_SERDES";
        /// `TG3_PHYFLG_MII_SERDES`.
        MII_SERDES = 5, "TG3_PHYFLG_MII_SERDES";
        /// `TG3_PHYFLG_IS_FET`.
        IS_FET = 6, "TG3_PHYFLG_IS_FET";
        /// `TG3_PHYFLG_10_100_ONLY`.
        TEN_100_ONLY = 7, "TG3_PHYFLG_10_100_ONLY";
        /// `TG3_PHYFLG_ENABLE_APD`.
        ENABLE_APD = 8, "TG3_PHYFLG_ENABLE_APD";
        /// `TG3_PHYFLG_CAPACITIVE_COUPLING`.
        CAPACITIVE_COUPLING = 9, "TG3_PHYFLG_CAPACITIVE_COUPLING";
        /// `TG3_PHYFLG_NO_ETH_WIRE_SPEED`.
        NO_ETH_WIRE_SPEED = 10, "TG3_PHYFLG_NO_ETH_WIRE_SPEED";
        /// `TG3_PHYFLG_JITTER_BUG`.
        JITTER_BUG = 11, "TG3_PHYFLG_JITTER_BUG";
        /// `TG3_PHYFLG_ADJUST_TRIM`.
        ADJUST_TRIM = 12, "TG3_PHYFLG_ADJUST_TRIM";
        /// `TG3_PHYFLG_ADC_BUG`.
        ADC_BUG = 13, "TG3_PHYFLG_ADC_BUG";
        /// `TG3_PHYFLG_5704_A0_BUG`.
        A0_BUG_5704 = 14, "TG3_PHYFLG_5704_A0_BUG";
        /// `TG3_PHYFLG_BER_BUG`.
        BER_BUG = 15, "TG3_PHYFLG_BER_BUG";
        /// `TG3_PHYFLG_SERDES_PREEMPHASIS`.
        SERDES_PREEMPHASIS = 16, "TG3_PHYFLG_SERDES_PREEMPHASIS";
        /// `TG3_PHYFLG_EEE_CAP`.
        EEE_CAP = 18, "TG3_PHYFLG_EEE_CAP";
        /// `TG3_PHYFLG_1G_ON_VAUX_OK`.
        G1_ON_VAUX_OK = 19, "TG3_PHYFLG_1G_ON_VAUX_OK";
        /// `TG3_PHYFLG_KEEP_LINK_ON_PWRDN`.
        KEEP_LINK_ON_PWRDN = 20, "TG3_PHYFLG_KEEP_LINK_ON_PWRDN";
        /// `TG3_PHYFLG_MDIX_STATE`.
        MDIX_STATE = 21, "TG3_PHYFLG_MDIX_STATE";
        /// `TG3_PHYFLG_DISABLE_1G_HD_ADV`.
        DISABLE_1G_HD_ADV = 22, "TG3_PHYFLG_DISABLE_1G_HD_ADV";
    }
}

impl PhyFlags {
    /// `TG3_PHYFLG_ANY_SERDES`.
    pub const ANY_SERDES: Self = Self::PHY_SERDES.with(Self::MII_SERDES);
}

flags! {
    /// The modes the link advertises (`ADVERTISED_*` as
    /// `tp->link_config.advertising` uses them).
    pub struct Advertise(u8) {
        /// `ADVERTISED_10baseT_Half`.
        HALF_10 = 0, "ADVERTISED_10baseT_Half";
        /// `ADVERTISED_10baseT_Full`.
        FULL_10 = 1, "ADVERTISED_10baseT_Full";
        /// `ADVERTISED_100baseT_Half`.
        HALF_100 = 2, "ADVERTISED_100baseT_Half";
        /// `ADVERTISED_100baseT_Full`.
        FULL_100 = 3, "ADVERTISED_100baseT_Full";
        /// `ADVERTISED_1000baseT_Half`.
        HALF_1000 = 4, "ADVERTISED_1000baseT_Half";
        /// `ADVERTISED_1000baseT_Full`.
        FULL_1000 = 5, "ADVERTISED_1000baseT_Full";
    }
}

impl Advertise {
    /// `ethtool_adv_to_mii_adv_t() & ADVERTISE_ALL`.
    #[must_use]
    pub const fn mii_adv(self) -> u16 {
        let mut v = 0;
        if self.contains(Self::HALF_10) {
            v |= ADVERTISE_10HALF;
        }
        if self.contains(Self::FULL_10) {
            v |= ADVERTISE_10FULL;
        }
        if self.contains(Self::HALF_100) {
            v |= ADVERTISE_100HALF;
        }
        if self.contains(Self::FULL_100) {
            v |= ADVERTISE_100FULL;
        }
        v
    }
    /// `ethtool_adv_to_mii_ctrl1000_t()`.
    #[must_use]
    pub const fn ctrl1000(self) -> u16 {
        let mut v = 0;
        if self.contains(Self::HALF_1000) {
            v |= ADVERTISE_1000HALF;
        }
        if self.contains(Self::FULL_1000) {
            v |= ADVERTISE_1000FULL;
        }
        v
    }
    /// `ethtool_adv_to_mmd_eee_adv_t()`: the EEE modes among these.
    #[must_use]
    pub const fn eee(self) -> u16 {
        let mut v = 0;
        if self.contains(Self::FULL_100) {
            v |= MDIO_EEE_100TX;
        }
        if self.contains(Self::FULL_1000) {
            v |= MDIO_EEE_1000T;
        }
        v
    }
}

/// What the link should be (`struct tg3_link_config`'s request half).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkConfig {
    /// `autoneg`.
    pub autoneg: bool,
    /// `advertising`.
    pub advertising: Advertise,
    /// `speed` with autonegotiation off.
    pub speed: Speed,
    /// `duplex` with autonegotiation off.
    pub duplex: Duplex,
    /// `flowctrl`: the PAUSE directions wanted.
    pub flowctrl: FcMode,
    /// `TG3_FLAG_PAUSE_AUTONEG`: resolve PAUSE from the advertisements.
    pub pause_autoneg: bool,
    /// EEE wanted (`tp->eee.eee_enabled`), on PHYs that can.
    pub eee: bool,
    /// `tp->eee.tx_lpi_enabled`.
    pub eee_tx_lpi: bool,
    /// `tp->eee.tx_lpi_timer` (µs, `TG3_CPMU_DBTMR1_LNKIDLE_2047US`).
    pub eee_lpi_timer: u32,
}

impl LinkConfig {
    /// `tg3_phy_init_link_config()` + `tg3_phy_probe()`'s defaults:
    /// autonegotiate every copper mode, PAUSE both ways by negotiation,
    /// EEE on with a 2047 µs LPI timer.
    pub const LINUX: Self = Self {
        autoneg: true,
        advertising: Advertise(0x3f),
        speed: Speed::M1000,
        duplex: Duplex::Full,
        flowctrl: FcMode::Full,
        pause_autoneg: true,
        eee: true,
        eee_tx_lpi: true,
        eee_lpi_timer: cpmu::DBTMR1_LNKIDLE_2047US,
    };
}

/// The link `tg3_setup_copper_phy()` found.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Link {
    /// `current_link_up`.
    pub up: bool,
    /// `active_speed`.
    pub speed: Option<Speed>,
    /// `active_duplex`.
    pub duplex: Option<Duplex>,
    /// `active_flowctrl`.
    pub flowctrl: FcMode,
    /// `TG3_PHYFLG_MDIX_STATE`.
    pub mdix: bool,
    /// The partner's advertisement (`MII_LPA`) when autonegotiated.
    pub lpa: u16,
}

/// The PHY as probed: address, id and the `TG3_PHYFLG_*` set.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    /// `tp->phy_addr`.
    pub addr: u8,
    /// `tp->phy_id` ([`compose_id`]).
    pub id: u32,
    /// `tp->phy_flags`.
    pub flags: PhyFlags,
    /// `tp->mi_mode`.
    pub mi_mode: u32,
    /// The APE lock that guards it (`tp->phy_ape_lock`).
    pub lock: Lock,
    /// `tp->phy_otp`: the 5784's PHY trim values (0: none).
    pub otp: u32,
    /// `tp->setlpicnt`: seconds until EEE's LPI is enabled after link-up.
    pub setlpicnt: u8,
}

/// `tg3_phy_probe()`'s composition of `MII_PHYSID1`/`2`: OUI bits into
/// 31:26 and 25:10, model and revision in 9:0 (not clause 22's).
#[inline]
#[must_use]
pub const fn compose_id(id1: u16, id2: u16) -> u32 {
    ((id1 as u32) << 10) | (((id2 as u32) & 0xfc00) << 16) | ((id2 as u32) & 0x03ff)
}

/// The same composition from `NIC_SRAM_DATA_PHY_ID` (`ID1` in 31:16, `ID2` in 15:0).
#[inline]
#[must_use]
pub const fn id_from_sram(v: u32) -> u32 {
    if v == 0 {
        return 0;
    }
    compose_id((v >> 16) as u16, v as u16)
}

/// `TG3_KNOWN_PHY_ID()` of a masked id.
#[must_use]
pub fn known(masked: u32) -> bool {
    id::KNOWN.contains(&masked)
}

/// `tg3_aux_stat_to_speed_duplex()`.
#[must_use]
pub const fn aux_stat_speed_duplex(val: u16, fet: bool) -> Option<(Speed, Duplex)> {
    Some(match val & MII_TG3_AUX_STAT_SPDMASK {
        0x0100 => (Speed::M10, Duplex::Half),
        0x0200 => (Speed::M10, Duplex::Full),
        0x0300 => (Speed::M100, Duplex::Half),
        0x0500 => (Speed::M100, Duplex::Full),
        0x0600 => (Speed::M1000, Duplex::Half),
        0x0700 => (Speed::M1000, Duplex::Full),
        _ if fet => (
            if val & MII_TG3_AUX_STAT_100 != 0 {
                Speed::M100
            } else {
                Speed::M10
            },
            if val & MII_TG3_AUX_STAT_FULL != 0 {
                Duplex::Full
            } else {
                Duplex::Half
            },
        ),
        _ => return None,
    })
}

impl Phy {
    async fn mdio<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        frame: MiCom,
    ) -> Result<u16> {
        let auto_poll = self.mi_mode & mi::MODE_AUTO_POLL != 0;
        if auto_poll {
            hw.wf(MAC_MI_MODE, self.mi_mode & !mi::MODE_AUTO_POLL);
            hw.delay(hw.t.mi_autopoll).await;
        }
        // linux: the lock's failure is ignored (`tg3_ape_lock()` result unused).
        match ape::lock(hw, a, self.lock).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hw.hal, Wait::ApeLock, r),
        }
        hw.regs.write(MAC_MI_COM, frame);
        let _ = hw.regs.read(MAC_MI_COM);
        let r = async {
            wait::bit(
                hw.hal,
                Wait::MiCom,
                hw.regs,
                MAC_MI_COM,
                MiCom::BUSY,
                false,
                hw.t.mdio,
            )
            .await?;
            hw.delay(hw.t.mdio_settle).await;
            let v = hw.regs.read(MAC_MI_COM);
            if v.0 == u32::MAX {
                return Err(Error::Gone);
            }
            Ok(v.get(MiCom::DATA) as u16)
        }
        .await;
        if auto_poll {
            hw.wf(MAC_MI_MODE, self.mi_mode);
            hw.delay(hw.t.mi_autopoll).await;
        }
        ape::unlock(hw, a, self.lock);
        r
    }

    /// `tg3_readphy()`.
    pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        reg: u8,
    ) -> Result<u16> {
        let f = MiCom(0)
            .with(MiCom::PHY_ADDR, u32::from(self.addr))
            .with(MiCom::REG_ADDR, u32::from(reg & 0x1f))
            .with(MiCom::CMD, MI_COM_CMD_READ)
            .with(MiCom::BUSY, 1);
        self.mdio(hw, a, f).await
    }

    /// `tg3_writephy()` (a FET has no `MII_CTRL1000` or `AUX_CTRL`: the
    /// write is skipped).
    pub async fn write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        reg: u8,
        val: u16,
    ) -> Result<()> {
        if self.flags.contains(PhyFlags::IS_FET) && (reg == MII_CTRL1000 || reg == MII_TG3_AUX_CTRL)
        {
            return Ok(());
        }
        let f = MiCom(0)
            .with(MiCom::PHY_ADDR, u32::from(self.addr))
            .with(MiCom::REG_ADDR, u32::from(reg & 0x1f))
            .with(MiCom::DATA, u32::from(val))
            .with(MiCom::CMD, MI_COM_CMD_WRITE)
            .with(MiCom::BUSY, 1);
        self.mdio(hw, a, f).await.map(|_| ())
    }

    /// `tg3_phy_auxctl_read()`: select shadow `sel` and read it.
    pub async fn auxctl_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        sel: u16,
    ) -> Result<u16> {
        self.write(
            hw,
            a,
            MII_TG3_AUX_CTRL,
            (sel << MII_TG3_AUXCTL_MISC_RDSEL_SHIFT) | MII_TG3_AUXCTL_SHDWSEL_MISC,
        )
        .await?;
        self.read(hw, a, MII_TG3_AUX_CTRL).await
    }

    /// `tg3_phy_auxctl_write()`.
    pub async fn auxctl_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        sel: u16,
        set: u16,
    ) -> Result<()> {
        let set = if sel == MII_TG3_AUXCTL_SHDWSEL_MISC {
            set | MII_TG3_AUXCTL_MISC_WREN
        } else {
            set
        };
        self.write(hw, a, MII_TG3_AUX_CTRL, set | sel).await
    }

    /// `tg3_phy_toggle_auxctl_smdsp()`: open or close the DSP.
    pub async fn smdsp<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        enable: bool,
    ) -> Result<()> {
        let v = self
            .auxctl_read(hw, a, MII_TG3_AUXCTL_SHDWSEL_AUXCTL)
            .await?;
        let v = if enable {
            v | MII_TG3_AUXCTL_ACTL_SMDSP_ENA
        } else {
            v & !MII_TG3_AUXCTL_ACTL_SMDSP_ENA
        };
        self.auxctl_write(
            hw,
            a,
            MII_TG3_AUXCTL_SHDWSEL_AUXCTL,
            v | MII_TG3_AUXCTL_ACTL_TX_6DB,
        )
        .await
    }

    /// `tg3_phydsp_write()`.
    pub async fn dsp_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        reg: u16,
        val: u16,
    ) -> Result<()> {
        self.write(hw, a, MII_TG3_DSP_ADDRESS, reg).await?;
        self.write(hw, a, MII_TG3_DSP_RW_PORT, val).await
    }

    /// `tg3_phydsp_read()`.
    pub async fn dsp_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        reg: u16,
    ) -> Result<u16> {
        self.write(hw, a, MII_TG3_DSP_ADDRESS, reg).await?;
        self.read(hw, a, MII_TG3_DSP_RW_PORT).await
    }

    /// `tg3_phy_shdw_write()`.
    pub async fn shdw_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        sel: u16,
        val: u16,
    ) -> Result<()> {
        self.write(hw, a, MII_TG3_MISC_SHDW, sel | val | MII_TG3_MISC_SHDW_WREN)
            .await
    }

    /// `tg3_phy_cl45_write()`: clause 45 through `MMD_CTRL`/`MMD_ADDRESS`.
    pub async fn cl45_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        devad: u8,
        addr: u16,
        val: u16,
    ) -> Result<()> {
        self.write(hw, a, MII_TG3_MMD_CTRL, u16::from(devad))
            .await?;
        self.write(hw, a, MII_TG3_MMD_ADDRESS, addr).await?;
        self.write(
            hw,
            a,
            MII_TG3_MMD_CTRL,
            MII_TG3_MMD_CTRL_DATA_NOINC | u16::from(devad),
        )
        .await?;
        self.write(hw, a, MII_TG3_MMD_ADDRESS, val).await
    }

    /// `tg3_phy_cl45_read()`.
    pub async fn cl45_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        devad: u8,
        addr: u16,
    ) -> Result<u16> {
        self.write(hw, a, MII_TG3_MMD_CTRL, u16::from(devad))
            .await?;
        self.write(hw, a, MII_TG3_MMD_ADDRESS, addr).await?;
        self.write(
            hw,
            a,
            MII_TG3_MMD_CTRL,
            MII_TG3_MMD_CTRL_DATA_NOINC | u16::from(devad),
        )
        .await?;
        self.read(hw, a, MII_TG3_MMD_ADDRESS).await
    }

    /// `tg3_bmcr_reset()`: `BMCR_RESET`, wait for it to clear, then 40 µs.
    pub async fn bmcr_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        self.write(hw, a, MII_BMCR, BMCR_RESET).await?;
        let mut w = wait::Paced::start(hw.hal, Wait::BmcrReset, hw.t.bmcr_reset);
        loop {
            let v = self.read(hw, a, MII_BMCR).await?;
            if v & BMCR_RESET == 0 {
                w.ready(());
                hw.delay(hw.t.bmcr_reset_settle).await;
                return Ok(());
            }
            w.not_yet(v).await?;
        }
    }

    /// `tg3_phy_fet_toggle_apd()`: a FET's auto power-down, behind its
    /// shadow-register enable.
    async fn fet_toggle_apd<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        enable: bool,
    ) -> Result<()> {
        let Ok(test) = self.read(hw, a, MII_TG3_FET_TEST).await else {
            return Ok(());
        };
        self.write(hw, a, MII_TG3_FET_TEST, test | MII_TG3_FET_SHADOW_EN)
            .await?;
        if let Ok(v) = self.read(hw, a, MII_TG3_FET_SHDW_AUXSTAT2).await {
            let v = if enable {
                v | MII_TG3_FET_SHDW_AUXSTAT2_APD
            } else {
                v & !MII_TG3_FET_SHDW_AUXSTAT2_APD
            };
            self.write(hw, a, MII_TG3_FET_SHDW_AUXSTAT2, v).await?;
        }
        self.write(hw, a, MII_TG3_FET_TEST, test).await
    }

    /// `tg3_phy_toggle_apd()`.
    async fn toggle_apd<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        chip: &Chip,
        enable: bool,
    ) -> Result<()> {
        if !chip.has(Class::PLUS_5705)
            || (chip.has(Class::PLUS_5717) && self.flags.contains(PhyFlags::MII_SERDES))
        {
            return Ok(());
        }
        if self.flags.contains(PhyFlags::IS_FET) {
            return self.fet_toggle_apd(hw, a, enable).await;
        }
        let mut reg = MII_TG3_MISC_SHDW_SCR5_LPED
            | MII_TG3_MISC_SHDW_SCR5_DLPTLM
            | MII_TG3_MISC_SHDW_SCR5_SDTL
            | MII_TG3_MISC_SHDW_SCR5_C125OE;
        if !chip.is(Asic::A5784) || !enable {
            reg |= MII_TG3_MISC_SHDW_SCR5_DLLAPD;
        }
        self.shdw_write(hw, a, MII_TG3_MISC_SHDW_SCR5_SEL, reg)
            .await?;
        let mut reg = MII_TG3_MISC_SHDW_APD_WKTM_84MS;
        if enable {
            reg |= MII_TG3_MISC_SHDW_APD_ENABLE;
        }
        self.shdw_write(hw, a, MII_TG3_MISC_SHDW_APD_SEL, reg).await
    }

    /// `tg3_phy_toggle_automdix()` (copper; a FET through its shadow registers).
    async fn automdix<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        chip: &Chip,
        enable: bool,
    ) -> Result<()> {
        if !chip.has(Class::PLUS_5705) || self.flags.intersects(PhyFlags::ANY_SERDES) {
            return Ok(());
        }
        if self.flags.contains(PhyFlags::IS_FET) {
            let Ok(test) = self.read(hw, a, MII_TG3_FET_TEST).await else {
                return Ok(());
            };
            self.write(hw, a, MII_TG3_FET_TEST, test | MII_TG3_FET_SHADOW_EN)
                .await?;
            if let Ok(v) = self.read(hw, a, MII_TG3_FET_SHDW_MISCCTRL).await {
                let v = if enable {
                    v | MII_TG3_FET_SHDW_MISCCTRL_MDIX
                } else {
                    v & !MII_TG3_FET_SHDW_MISCCTRL_MDIX
                };
                self.write(hw, a, MII_TG3_FET_SHDW_MISCCTRL, v).await?;
            }
            return self.write(hw, a, MII_TG3_FET_TEST, test).await;
        }
        let v = self.auxctl_read(hw, a, MII_TG3_AUXCTL_SHDWSEL_MISC).await?;
        let v = if enable {
            v | MII_TG3_AUXCTL_MISC_FORCE_AMDIX
        } else {
            v & !MII_TG3_AUXCTL_MISC_FORCE_AMDIX
        };
        self.auxctl_write(hw, a, MII_TG3_AUXCTL_SHDWSEL_MISC, v)
            .await
    }

    /// `tg3_phy_set_wirespeed()`: Ethernet@WireSpeed (downshift) on.
    pub async fn set_wirespeed<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        if self.flags.contains(PhyFlags::NO_ETH_WIRE_SPEED) {
            return Ok(());
        }
        let v = self.auxctl_read(hw, a, MII_TG3_AUXCTL_SHDWSEL_MISC).await?;
        self.auxctl_write(
            hw,
            a,
            MII_TG3_AUXCTL_SHDWSEL_MISC,
            v | MII_TG3_AUXCTL_MISC_WIRESPD_EN,
        )
        .await
    }

    /// `tg3_phy_apply_otp()`: the 5784's trims into the DSP.
    async fn apply_otp<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        let otp = self.otp;
        if otp == 0 {
            return Ok(());
        }
        self.smdsp(hw, a, true).await?;
        let field = |mask: u32, shift: u32| ((otp & mask) >> shift) as u16;
        self.dsp_write(hw, a, 0x0001, field(0xe0, 1) | 0x0007)
            .await?;
        self.dsp_write(hw, a, 0x001f, field(0x300, 1) | field(0x400, 1))
            .await?;
        self.dsp_write(hw, a, 0x601f, field(0x800, 11) | 0x0002)
            .await?;
        self.dsp_write(hw, a, 0x0f75, field(0xff00_0000, 24))
            .await?;
        self.dsp_write(hw, a, 0x0f96, field(0xf000, 8)).await?;
        self.dsp_write(
            hw,
            a,
            0x0f97,
            field(0x00e0_0000, 11) | field(0x001c_0000, 16),
        )
        .await?;
        self.smdsp(hw, a, false).await
    }

    /// `tg3_wait_macro_done()`: the DSP macro's busy bit (`MII_TG3_DSP_CONTROL`
    /// bit 12) to clear, at most 100 looks.
    async fn wait_macro_done<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        let mut w = wait::Paced::start(hw.hal, Wait::DspMacro, hw.t.dsp_macro);
        loop {
            match self.read(hw, a, MII_TG3_DSP_CONTROL).await {
                Ok(v) if v & 0x1000 == 0 => {
                    w.ready(());
                    return Ok(());
                }
                Err(Error::Gone) => return Err(Error::Gone),
                Ok(v) => w.not_yet(v).await?,
                Err(_) => w.not_yet_unread().await?,
            }
        }
    }

    /// `tg3_phy_write_and_check_testpat()`: write a test pattern into each
    /// of the four channels' DSP and read it back. `Err` with `reset` set
    /// when a macro hung (the PHY needs a reset), without when the pattern
    /// came back wrong.
    async fn write_and_check_testpat<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> core::result::Result<(), TestPat> {
        const TEST_PAT: [[u16; 6]; 4] = [
            [0x5555, 0x0005, 0x2aaa, 0x000a, 0x3456, 0x0003],
            [0x2aaa, 0x000a, 0x3333, 0x0003, 0x789a, 0x0005],
            [0x5a5a, 0x0005, 0x2a6a, 0x000a, 0x1bcd, 0x0003],
            [0x2a5a, 0x000a, 0x33c3, 0x0003, 0x2ef1, 0x0005],
        ];
        let hung = |e: Error| match e {
            Error::Gone => TestPat::Gone,
            _ => TestPat::Reset,
        };
        for (chan, pat) in TEST_PAT.iter().enumerate() {
            let base = (chan as u16 * 0x2000) | 0x0200;
            self.write(hw, a, MII_TG3_DSP_ADDRESS, base)
                .await
                .map_err(hung)?;
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0002)
                .await
                .map_err(hung)?;
            for &w in pat {
                self.write(hw, a, MII_TG3_DSP_RW_PORT, w)
                    .await
                    .map_err(hung)?;
            }
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0202)
                .await
                .map_err(hung)?;
            self.wait_macro_done(hw, a).await.map_err(hung)?;
            self.write(hw, a, MII_TG3_DSP_ADDRESS, base)
                .await
                .map_err(hung)?;
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0082)
                .await
                .map_err(hung)?;
            self.wait_macro_done(hw, a).await.map_err(hung)?;
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0802)
                .await
                .map_err(hung)?;
            self.wait_macro_done(hw, a).await.map_err(hung)?;
            for pair in pat.as_chunks::<2>().0 {
                let low = self.read(hw, a, MII_TG3_DSP_RW_PORT).await.map_err(hung)?;
                let high = self.read(hw, a, MII_TG3_DSP_RW_PORT).await.map_err(hung)?;
                self.wait_macro_done(hw, a).await.map_err(hung)?;
                if low & 0x7fff != pair[0] || high & 0x000f != pair[1] {
                    let w = async || -> Result<()> {
                        self.write(hw, a, MII_TG3_DSP_ADDRESS, 0x000b).await?;
                        self.write(hw, a, MII_TG3_DSP_RW_PORT, 0x4001).await?;
                        self.write(hw, a, MII_TG3_DSP_RW_PORT, 0x4005).await
                    };
                    w().await.map_err(hung)?;
                    return Err(TestPat::Mismatch);
                }
            }
        }
        Ok(())
    }

    /// `tg3_phy_reset_chanpat()`: zero each channel's pattern.
    async fn reset_chanpat<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        for chan in 0..4u16 {
            self.write(hw, a, MII_TG3_DSP_ADDRESS, (chan * 0x2000) | 0x0200)
                .await?;
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0002).await?;
            for _ in 0..6 {
                self.write(hw, a, MII_TG3_DSP_RW_PORT, 0).await?;
            }
            self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0202).await?;
            self.wait_macro_done(hw, a).await?;
        }
        Ok(())
    }

    /// `tg3_phy_reset_5703_4_5()`: the PHY reset of the 5703, 5704 and
    /// 5705: with the transmitter off, full-duplex gigabit as master, write
    /// and verify a DSP test pattern (up to 10 tries, resetting the PHY
    /// again when a macro hangs), then clear the patterns and restore.
    async fn reset_5703_4_5<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        let mut retries = 10;
        let mut do_reset = true;
        let mut phy9_orig = 0;
        loop {
            if do_reset {
                self.bmcr_reset(hw, a).await?;
                do_reset = false;
            }
            // "Disable transmitter and interrupt."
            let next = async {
                let Ok(ext) = self.read(hw, a, MII_TG3_EXT_CTRL).await else {
                    return Ok(false);
                };
                self.write(hw, a, MII_TG3_EXT_CTRL, ext | 0x3000).await?;
                // "Set full-duplex, 1000 mbps."
                self.write(hw, a, MII_BMCR, BMCR_FULLDPLX | BMCR_SPEED1000)
                    .await?;
                // "Set to master mode."
                let Ok(p9) = self.read(hw, a, MII_CTRL1000).await else {
                    return Ok(false);
                };
                phy9_orig = p9;
                self.write(
                    hw,
                    a,
                    MII_CTRL1000,
                    CTL1000_AS_MASTER | CTL1000_ENABLE_MASTER,
                )
                .await?;
                self.smdsp(hw, a, true).await?;
                // "Block the PHY control access."
                self.dsp_write(hw, a, 0x8005, 0x0800).await?;
                match self.write_and_check_testpat(hw, a).await {
                    Ok(()) => Ok(true),
                    Err(TestPat::Gone) => Err(Error::Gone),
                    Err(TestPat::Reset) => {
                        do_reset = true;
                        Ok(false)
                    }
                    Err(TestPat::Mismatch) => Ok(false),
                }
            }
            .await?;
            retries -= 1;
            if next || retries == 0 {
                break;
            }
        }
        self.reset_chanpat(hw, a).await?;
        self.dsp_write(hw, a, 0x8005, 0x0000).await?;
        self.write(hw, a, MII_TG3_DSP_ADDRESS, 0x8200).await?;
        self.write(hw, a, MII_TG3_DSP_CONTROL, 0x0000).await?;
        self.smdsp(hw, a, false).await?;
        self.write(hw, a, MII_CTRL1000, phy9_orig).await?;
        let ext = self.read(hw, a, MII_TG3_EXT_CTRL).await?;
        self.write(hw, a, MII_TG3_EXT_CTRL, ext & !0x3000).await
    }

    /// `tg3_init_5401phy_dsp()`: the BCM5401's tap power management off,
    /// the extended packet length on, and its DSP fix-ups.
    pub async fn init_5401_dsp<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        self.auxctl_write(hw, a, MII_TG3_AUXCTL_SHDWSEL_AUXCTL, 0x4c20)
            .await?;
        self.dsp_write(hw, a, 0x0012, 0x1804).await?;
        self.dsp_write(hw, a, 0x0013, 0x1204).await?;
        self.dsp_write(hw, a, 0x8006, 0x0132).await?;
        self.dsp_write(hw, a, 0x8006, 0x0232).await?;
        self.dsp_write(hw, a, 0x201f, 0x0a20).await?;
        hw.delay(hw.t.bmcr_reset_settle).await;
        Ok(())
    }

    /// `tg3_phy_reset()`: on a 5906 power the EPHY up; read `BMSR` twice;
    /// the 5703/5704/5705 test-pattern reset, or the 5784 10 Mb/s
    /// receive-only fix around `tg3_bmcr_reset()`, the 5784/5761 AX
    /// gigabit MAC clock, (not for a 5717-class SerDes) the OTP trims and
    /// auto power-down; then the ADC and 5704 A0 bugs, the BER/jitter DSP
    /// fixes, the extended packet length (the BCM5401's fixed value) and
    /// FIFO elasticity on jumbo-capable chips, the 5762 A0 DSP value,
    /// automatic MDI-X and wire speed.
    pub async fn reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        chip: &Chip,
    ) -> Result<()> {
        if chip.is(Asic::A5906) {
            let v = hw.r(GRC_MISC_CFG);
            hw.wf(GRC_MISC_CFG, v & !grc_misc_cfg::EPHY_IDDQ);
            hw.delay(hw.t.bmcr_reset_settle).await;
        }
        self.read(hw, a, MII_BMSR).await?;
        self.read(hw, a, MII_BMSR).await?;
        if chip.is(Asic::A5703) || chip.is(Asic::A5704) || chip.is(Asic::A5705) {
            self.reset_5703_4_5(hw, a).await?;
        } else {
            let mut cpmuctrl = 0;
            if chip.is(Asic::A5784) && !chip.cpmu_5784_ax {
                cpmuctrl = hw.r(TG3_CPMU_CTRL);
                if cpmuctrl & cpmu::CTRL_GPHY_10MB_RXONLY != 0 {
                    hw.w(TG3_CPMU_CTRL, cpmuctrl & !cpmu::CTRL_GPHY_10MB_RXONLY);
                }
            }
            self.bmcr_reset(hw, a).await?;
            if cpmuctrl & cpmu::CTRL_GPHY_10MB_RXONLY != 0 {
                self.dsp_write(
                    hw,
                    a,
                    MII_TG3_DSP_EXP8,
                    MII_TG3_DSP_EXP8_AEDW | MII_TG3_DSP_EXP8_REJ2MHZ,
                )
                .await?;
                hw.w(TG3_CPMU_CTRL, cpmuctrl);
            }
            if chip.lspd_1000mb_fix {
                let v = hw.r(TG3_CPMU_LSPD_1000MB_CLK);
                if v & cpmu::LSPD_1000MB_MACCLK_MASK == cpmu::LSPD_1000MB_MACCLK_12_5 {
                    hw.delay(hw.t.bmcr_reset_settle).await;
                    hw.wf(TG3_CPMU_LSPD_1000MB_CLK, v & !cpmu::LSPD_1000MB_MACCLK_MASK);
                }
            }
            if chip.has(Class::PLUS_5717) && self.flags.contains(PhyFlags::MII_SERDES) {
                return Ok(());
            }
            self.apply_otp(hw, a).await?;
            self.toggle_apd(hw, a, chip, self.flags.contains(PhyFlags::ENABLE_APD))
                .await?;
        }
        // out:
        if self.flags.contains(PhyFlags::ADC_BUG) && self.smdsp(hw, a, true).await.is_ok() {
            self.dsp_write(hw, a, 0x201f, 0x2aaa).await?;
            self.dsp_write(hw, a, 0x000a, 0x0323).await?;
            self.smdsp(hw, a, false).await?;
        }
        if self.flags.contains(PhyFlags::A0_BUG_5704) {
            self.write(hw, a, MII_TG3_MISC_SHDW, 0x8d68).await?;
            self.write(hw, a, MII_TG3_MISC_SHDW, 0x8d68).await?;
        }
        if self.flags.contains(PhyFlags::BER_BUG) {
            if self.smdsp(hw, a, true).await.is_ok() {
                self.dsp_write(hw, a, 0x000a, 0x310b).await?;
                self.dsp_write(hw, a, 0x201f, 0x9506).await?;
                self.dsp_write(hw, a, 0x401f, 0x14e2).await?;
                self.smdsp(hw, a, false).await?;
            }
        } else if self.flags.contains(PhyFlags::JITTER_BUG) && self.smdsp(hw, a, true).await.is_ok()
        {
            self.write(hw, a, MII_TG3_DSP_ADDRESS, 0x000a).await?;
            if self.flags.contains(PhyFlags::ADJUST_TRIM) {
                self.write(hw, a, MII_TG3_DSP_RW_PORT, 0x110b).await?;
                self.write(hw, a, MII_TG3_TEST1, MII_TG3_TEST1_TRIM_EN | 0x4)
                    .await?;
            } else {
                self.write(hw, a, MII_TG3_DSP_RW_PORT, 0x010b).await?;
            }
            self.smdsp(hw, a, false).await?;
        }
        // "Set Extended packet length bit (bit 14) on all chips that
        // support jumbo frames" (read-modify-write; "Cannot do
        // read-modify-write on 5401"), and "phy register 0x10 bit 0 to
        // high fifo elasticity".
        if self.id & id::MASK == id::BCM5401 {
            self.auxctl_write(hw, a, MII_TG3_AUXCTL_SHDWSEL_AUXCTL, 0x4c20)
                .await?;
        } else if chip.jumbo_capable
            && let Ok(v) = self.auxctl_read(hw, a, MII_TG3_AUXCTL_SHDWSEL_AUXCTL).await
        {
            self.auxctl_write(
                hw,
                a,
                MII_TG3_AUXCTL_SHDWSEL_AUXCTL,
                v | MII_TG3_AUXCTL_ACTL_EXTPKTLEN,
            )
            .await?;
        }
        if chip.jumbo_capable
            && let Ok(v) = self.read(hw, a, MII_TG3_EXT_CTRL).await
        {
            self.write(hw, a, MII_TG3_EXT_CTRL, v | MII_TG3_EXT_CTRL_FIFO_ELASTIC)
                .await?;
        }
        if chip.is(Asic::A5906) {
            // "adjust output voltage"
            self.write(hw, a, MII_TG3_FET_PTEST, 0x12).await?;
        }
        if chip.phydsp_5762_a0 {
            self.dsp_write(hw, a, 0xffb, 0x4000).await?;
        }
        self.automdix(hw, a, chip, true).await?;
        self.set_wirespeed(hw, a).await
    }

    /// `tg3_phy_autoneg_cfg()`: `MII_ADVERTISE` (CSMA, the copper modes,
    /// PAUSE), `MII_CTRL1000` unless 10/100-only, and on an EEE PHY the
    /// EEE advertisement and the per-ASIC DSP taps.
    pub async fn autoneg_cfg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        chip: &Chip,
        adv: Advertise,
        fc: FcMode,
        eee: bool,
    ) -> Result<()> {
        let new_adv = ADVERTISE_CSMA | (adv.mii_adv() & ADVERTISE_ALL) | pause::advertise(fc);
        self.write(hw, a, MII_ADVERTISE, new_adv).await?;
        if !self.flags.contains(PhyFlags::TEN_100_ONLY) {
            self.write(hw, a, MII_CTRL1000, adv.ctrl1000()).await?;
        }
        if !self.flags.contains(PhyFlags::EEE_CAP) {
            return Ok(());
        }
        hw.w(
            TG3_CPMU_EEE_MODE,
            hw.r(TG3_CPMU_EEE_MODE) & !cpmu::EEEMD_LPI_ENABLE,
        );
        self.smdsp(hw, a, true).await?;
        let mut val = if eee { adv.eee() } else { 0 };
        if self
            .cl45_write(hw, a, MDIO_MMD_AN, MDIO_AN_EEE_ADV, val)
            .await
            .is_err()
        {
            val = 0;
        }
        match chip.asic() {
            Asic::A5717 | Asic::A57765 | Asic::A57766 | Asic::A5719 => {
                let tap = if val != 0 {
                    MII_TG3_DSP_TAP26_ALNOKO
                        | MII_TG3_DSP_TAP26_RMRXSTO
                        | MII_TG3_DSP_TAP26_OPCSINPT
                } else {
                    0
                };
                self.dsp_write(hw, a, MII_TG3_DSP_TAP26, tap).await?;
                self.ch34tp2(hw, a).await?;
            }
            Asic::A5720 | Asic::A5762 => self.ch34tp2(hw, a).await?,
            _ => {}
        }
        self.smdsp(hw, a, false).await
    }

    async fn ch34tp2<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
    ) -> Result<()> {
        if let Ok(v) = self.dsp_read(hw, a, MII_TG3_DSP_CH34TP2).await {
            self.dsp_write(hw, a, MII_TG3_DSP_CH34TP2, v | MII_TG3_DSP_CH34TP2_HIBW01)
                .await?;
        }
        Ok(())
    }

    /// `tg3_phy_copper_an_config_ok()`: do `MII_ADVERTISE` and
    /// `MII_CTRL1000` hold what the configuration wants? Returns the
    /// local advertisement when they do.
    pub async fn an_config_ok<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        cfg: &LinkConfig,
        full_duplex: bool,
    ) -> Result<Option<u16>> {
        let mut tgt = cfg.advertising.mii_adv() & ADVERTISE_ALL;
        let mut msk = ADVERTISE_ALL;
        if full_duplex {
            tgt |= pause::advertise(cfg.flowctrl);
            msk |= ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM;
        }
        let lcl = self.read(hw, a, MII_ADVERTISE).await?;
        if lcl & msk != tgt {
            return Ok(None);
        }
        if !self.flags.contains(PhyFlags::TEN_100_ONLY) {
            let tgt = cfg.advertising.ctrl1000();
            let ctrl =
                self.read(hw, a, MII_CTRL1000).await? & (ADVERTISE_1000HALF | ADVERTISE_1000FULL);
            if ctrl != tgt {
                return Ok(None);
            }
        }
        Ok(Some(lcl))
    }

    /// `tg3_phy_copper_begin()`: start autonegotiation (or force the
    /// configured speed and duplex, dropping the link through loopback
    /// first when `BMCR` changes).
    pub async fn copper_begin<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        a: Option<&Ape>,
        chip: &Chip,
        cfg: &LinkConfig,
    ) -> Result<()> {
        if cfg.autoneg {
            let mut adv = cfg.advertising;
            if self.flags.contains(PhyFlags::TEN_100_ONLY) {
                adv = adv
                    .without(Advertise::HALF_1000)
                    .without(Advertise::FULL_1000);
            }
            self.autoneg_cfg(hw, a, chip, adv, cfg.flowctrl, cfg.eee)
                .await?;
            return self
                .write(hw, a, MII_BMCR, BMCR_ANENABLE | BMCR_ANRESTART)
                .await;
        }
        let mut bmcr = match cfg.speed {
            Speed::M100 => BMCR_SPEED100,
            Speed::M1000 => BMCR_SPEED1000,
            _ => 0,
        };
        if cfg.duplex == Duplex::Full {
            bmcr |= BMCR_FULLDPLX;
        }
        let orig = self.read(hw, a, MII_BMCR).await?;
        if orig != bmcr {
            self.write(hw, a, MII_BMCR, BMCR_LOOPBACK).await?;
            let mut w = wait::Paced::start(hw.hal, Wait::ForcedLinkDown, hw.t.forced_link_down);
            loop {
                self.read(hw, a, MII_BMSR).await?;
                let s = self.read(hw, a, MII_BMSR).await?;
                if s & BMSR_LSTATUS == 0 {
                    w.ready(());
                    hw.delay(hw.t.bmcr_reset_settle).await;
                    break;
                }
                if w.not_yet(s).await.is_err() {
                    break;
                }
            }
            self.write(hw, a, MII_BMCR, bmcr).await?;
            hw.delay(hw.t.bmcr_reset_settle).await;
        }
        Ok(())
    }

    /// `tg3_setup_eee()`: the CPMU's EEE link-idle sources, exit time,
    /// mode and debounce timers.
    pub fn setup_eee<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        chip: &Chip,
        cfg: &LinkConfig,
        ape_enabled: bool,
    ) {
        let mut v = cpmu::EEE_LNKIDL_PCIE_NL0 | cpmu::EEE_LNKIDL_UART_IDL;
        if chip.rev == ChipRevId::CHIPREV_ID_57765_A0 {
            v |= cpmu::EEE_LNKIDL_APE_TX_MT;
        }
        hw.wf(TG3_CPMU_EEE_LNKIDL_CTRL, v);
        hw.wf(TG3_CPMU_EEE_CTRL, cpmu::EEE_CTRL_EXIT_20_1_US);
        let mut mode = cpmu::EEEMD_ERLY_L1_XIT_DET
            | if cfg.eee_tx_lpi {
                cpmu::EEEMD_LPI_IN_TX
            } else {
                0
            }
            | cpmu::EEEMD_LPI_IN_RX
            | cpmu::EEEMD_EEE_ENABLE;
        if !chip.is(Asic::A5717) {
            mode |= cpmu::EEEMD_SND_IDX_DET_EN;
        }
        if ape_enabled {
            mode |= cpmu::EEEMD_APE_TX_DET_EN;
        }
        hw.wf(TG3_CPMU_EEE_MODE, if cfg.eee { mode } else { 0 });
        hw.wf(
            TG3_CPMU_EEE_DBTMR1,
            cpmu::DBTMR1_PCIEXIT_2047US | (cfg.eee_lpi_timer & 0xffff),
        );
        hw.wf(
            TG3_CPMU_EEE_DBTMR2,
            cpmu::DBTMR2_APE_TX_2047US | cpmu::DBTMR2_TXIDXEQ_2047US,
        );
    }
}

/// `TG3_CL45_D7_EEERES_STAT`: the EEE resolution (clause 45, device 7).
pub const TG3_CL45_D7_EEERES_STAT: u16 = 0x803e;
/// `TG3_CL45_D7_EEERES_STAT_LP_100TX`.
pub const EEERES_LP_100TX: u16 = 0x0002;
/// `TG3_CL45_D7_EEERES_STAT_LP_1000T`.
pub const EEERES_LP_1000T: u16 = 0x0004;
/// `TG3_CPMU_EEE_CTRL_EXIT_16_5_US`.
pub const EEE_CTRL_EXIT_16_5_US: u32 = 0x19d;
/// `TG3_CPMU_EEE_CTRL_EXIT_36_US`.
pub const EEE_CTRL_EXIT_36_US: u32 = 0x384;

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn ids() {
        // BCM5720C (PHYSID1 0x0362, PHYSID2 0x5f60) and BCM5762.
        assert_eq!(compose_id(0x0362, 0x5f60), id::BCM5720C);
        assert_eq!(compose_id(0x600d, 0x8780), id::BCM5762);
        assert!(known(id::BCM5720C));
        assert!(!known(0x1234_5670));
        assert_eq!(id_from_sram(0), 0);
        assert_eq!(
            aux_stat_speed_duplex(0x0700, false),
            Some((Speed::M1000, Duplex::Full))
        );
        assert_eq!(
            aux_stat_speed_duplex(0x0300, false),
            Some((Speed::M100, Duplex::Half))
        );
        assert_eq!(aux_stat_speed_duplex(0x0400, false), None);
        assert_eq!(
            aux_stat_speed_duplex(0x0009, true),
            Some((Speed::M100, Duplex::Full))
        );
    }

    #[test]
    fn advertisement() {
        let all = Advertise(0x3f);
        assert_eq!(all.mii_adv(), ADVERTISE_ALL);
        assert_eq!(all.ctrl1000(), ADVERTISE_1000FULL | ADVERTISE_1000HALF);
        assert_eq!(all.eee(), MDIO_EEE_100TX | MDIO_EEE_1000T);
        assert_eq!(pause::advertise(FcMode::Full), ADVERTISE_PAUSE_CAP);
    }

    proptest! {
        /// `compose_id` keeps every bit of `PHYSID2`'s model/revision and
        /// `PHYSID1`, in disjoint places.
        #[test]
        fn compose_is_injective(a: u16, b: u16, c: u16, d: u16) {
            prop_assume!((a, b) != (c, d));
            prop_assert_ne!(compose_id(a, b), compose_id(c, d));
        }
    }
}
