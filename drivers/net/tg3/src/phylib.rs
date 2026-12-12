//! The external PHYs of the 5785 and 57780 (`TG3_FLAG_USE_PHYLIB`): the
//! little of Linux's phylib and PHY drivers these parts need, over the
//! chip's own MDIO ([`Phy::read`]/[`Phy::write`], `tg3_mdio_read()`).
//!
//! * attach (`tg3_mdio_init()`): wake a powered-down PHY, read its id
//!   (`get_phy_c22_id()`), bind the driver Linux would
//!   ([`Driver::bind`]), read its abilities (`genphy_read_abilities()`),
//!   and take tg3's interface, `PHY_BRCM_*` flags and FET flag from it;
//!   on a 5785 program the MAC's PHY interface ([`ExtPhy::config_5785`]);
//! * `tg3_phy_init()`: reset, then the driver's `config_init` and
//!   `config_intr` (interrupts off: phylib polls) — `bcm54xx_config_init()`
//!   (BCM50610, BCM50610M, BCM57780), `brcm_fet_config_init()` (BCMAC131),
//!   `rtl8211c_config_init()` — and the speed cap;
//! * `phy_start_aneg()`: `genphy_config_aneg()` (and `rtl8211_config_aneg()`);
//! * the state machine's look: `genphy_read_status()`.
//!
//! The MAC half (`tg3_adjust_link()`) is the controller's
//! ([`Controller::check_link`](crate::Controller::check_link)).

use eth::mii::{
    ADVERTISE_100BASE4, ADVERTISE_1000FULL, ADVERTISE_1000HALF, ADVERTISE_ALL,
    ADVERTISE_PAUSE_ASYM, ADVERTISE_PAUSE_CAP, BMCR_ANENABLE, BMCR_ANRESTART, BMCR_ISOLATE,
    BMCR_LOOPBACK, BMCR_PDOWN, BMCR_RESET, BMSR_ANEGCOMPLETE, BMSR_ESTATEN, BMSR_LSTATUS,
    CTL1000_AS_MASTER, CTL1000_ENABLE_MASTER, LPA_1000MSFAIL, MII_ADVERTISE, MII_BMCR, MII_BMSR,
    MII_CTRL1000, MII_ESTATUS, MII_LPA, MII_PHYSID1, MII_PHYSID2, MII_STAT1000,
};
use eth::pause::{self, FcMode};
use eth::{Duplex, Speed};
use hw::{Diag, Mmio, Sleep};

use crate::ctx::Hw;
use crate::error::{Error, Result, Unsupported, Wait};
use crate::phy::{Advertise, LinkConfig, Phy};
use crate::regs::{MAC_EXT_RGMII_MODE, MAC_PHYCFG1, MAC_PHYCFG2};
use crate::wire::phylib::{self as wp, Attach, BrcmFlags, Driver, Interface, PhyStatus, Rgmii};

/// The Broadcom and Realtek registers the PHY drivers write
/// (`include/linux/brcmphy.h`).
#[allow(missing_docs)]
pub mod reg {
    /// `MII_BCM54XX_ECR`.
    pub const BCM54XX_ECR: u8 = 0x10;
    pub const BCM54XX_ECR_IM: u16 = 0x1000;
    pub const BCM54XX_ECR_FIFOE: u16 = 0x0001;
    /// `MII_BCM54XX_EXP_DATA`.
    pub const BCM54XX_EXP_DATA: u8 = 0x15;
    /// `MII_BCM54XX_EXP_SEL`.
    pub const BCM54XX_EXP_SEL: u8 = 0x17;
    /// `MII_BCM54XX_AUX_CTL`.
    pub const BCM54XX_AUX_CTL: u8 = 0x18;
    /// `MII_BCM54XX_ISR`.
    pub const BCM54XX_ISR: u8 = 0x1a;
    /// `MII_BCM54XX_IMR`.
    pub const BCM54XX_IMR: u8 = 0x1b;
    pub const BCM54XX_INT_LINK: u16 = 0x0002;
    pub const BCM54XX_INT_SPEED: u16 = 0x0004;
    pub const BCM54XX_INT_DUPLEX: u16 = 0x0008;
    /// `MII_BCM54XX_SHD`.
    pub const BCM54XX_SHD: u8 = 0x1c;
    pub const BCM54XX_SHD_WRITE: u16 = 0x8000;
    pub const AUXCTL_SHDWSEL_AUXCTL: u16 = 0x00;
    pub const AUXCTL_ACTL_TX_6DB: u16 = 0x0400;
    pub const AUXCTL_ACTL_SMDSP_ENA: u16 = 0x0800;
    pub const AUXCTL_ACTL_EXT_PKT_LEN: u16 = 0x4000;
    pub const AUXCTL_SHDWSEL_MISC: u16 = 0x07;
    pub const AUXCTL_MISC_RGMII_SKEW_EN: u16 = 0x0100;
    pub const AUXCTL_MISC_WREN: u16 = 0x8000;
    /// `BCM54XX_SHD_SCR3` and bits.
    pub const SHD_SCR3: u16 = 0x05;
    pub const SHD_SCR3_DEF_CLK125: u16 = 0x0001;
    pub const SHD_SCR3_DLLAPD_DIS: u16 = 0x0002;
    pub const SHD_SCR3_TRDDAPD: u16 = 0x0004;
    /// `BCM54XX_SHD_APD`.
    pub const SHD_APD: u16 = 0x0a;
    pub const SHD_APD_EN: u16 = 0x0020;
    /// `BCM54XX_SHD_RGMII_MODE`.
    pub const SHD_RGMII_MODE: u16 = 0x0b;
    /// `BCM54XX_SHD_LEDS1`.
    pub const SHD_LEDS1: u16 = 0x0d;
    /// `BCM54810_SHD_CLK_CTL`.
    pub const SHD_CLK_CTL: u16 = 0x03;
    pub const SHD_CLK_CTL_GTXCLK_EN: u16 = 1 << 9;
    /// `BCM_LED_SRC_MULTICOLOR1`.
    pub const LED_SRC_MULTICOLOR1: u16 = 0xa;
    /// `BCM_EXP_MULTICOLOR`.
    pub const EXP_MULTICOLOR: u16 = 0x0f04;
    pub const LED_MULTICOLOR_IN_PHASE: u16 = 1 << 8;
    /// Expansion registers of `bcm54xx_phydsp_config()` and `bcm50610_a0_workaround()`.
    pub const EXP_AADJ1CH0: u16 = 0x001f;
    pub const EXP_AADJ1CH0_SWP_ABCD_OEN: u16 = 0x0200;
    pub const EXP_AADJ1CH0_SWSEL_THPF: u16 = 0x0100;
    pub const EXP_AADJ1CH3: u16 = 0x601f;
    pub const EXP_AADJ1CH3_ADCCKADJ: u16 = 0x0002;
    pub const EXP_EXP08: u16 = 0x0f08;
    pub const EXP_EXP08_RJCT_2MHZ: u16 = 0x0001;
    pub const EXP_EXP75: u16 = 0x0f75;
    pub const EXP_EXP75_VDACCTRL: u16 = 0x003c;
    pub const EXP_EXP75_CM_OSC: u16 = 0x0001;
    pub const EXP_EXP96: u16 = 0x0f96;
    pub const EXP_EXP96_MYST: u16 = 0x0010;
    pub const EXP_EXP97: u16 = 0x0f97;
    pub const EXP_EXP97_MYST: u16 = 0x0c0c;
    /// `BCM54XX_WOL_INT_STATUS`.
    pub const WOL_INT_STATUS: u16 = 0x0e94;
    /// `MII_BRCM_FET_INTREG` and bits.
    pub const FET_INTREG: u8 = 0x1a;
    pub const FET_IR_MASK: u16 = 0x0100;
    pub const FET_IR_LINK_EN: u16 = 0x0200;
    pub const FET_IR_SPEED_EN: u16 = 0x0400;
    pub const FET_IR_DUPLEX_EN: u16 = 0x0800;
    pub const FET_IR_ENABLE: u16 = 0x4000;
    /// `MII_BRCM_FET_BRCMTEST`.
    pub const FET_BRCMTEST: u8 = 0x1f;
    pub const FET_BT_SRE: u16 = 0x0080;
    /// Shadow registers behind `FET_BT_SRE`.
    pub const FET_SHDW_MISCCTRL: u8 = 0x10;
    pub const FET_SHDW_MC_FAME: u16 = 0x4000;
    pub const FET_SHDW_AUXMODE4: u8 = 0x1a;
    pub const FET_SHDW_AM4_LED_MASK: u16 = 0x0003;
    pub const FET_SHDW_AM4_LED_MODE1: u16 = 0x0001;
    pub const FET_SHDW_AUXSTAT2: u8 = 0x1b;
    pub const FET_SHDW_AS2_APDE: u16 = 0x0020;
    /// The vendor's magic in `rtl8211_config_aneg()`.
    pub const RTL8211_MAGIC_17: u8 = 0x17;
    pub const RTL8211_MAGIC_0E: u8 = 0x0e;
}

#[allow(clippy::wildcard_imports)]
use reg::*;

/// The external PHY as attached: what phylib knows of it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ExtPhy {
    /// `phydev->phy_id` (`PHYSID1 << 16 | PHYSID2`).
    pub id: u32,
    /// The bound driver.
    pub driver: Driver,
    /// tg3's decisions from it.
    pub attach: Attach,
    /// `phydev->supported` modes (after `phy_set_max_speed()`).
    pub supported: Advertise,
    /// `phydev->is_gigabit_capable` (`BMSR_ESTATEN`).
    pub gigabit: bool,
    /// What the last `genphy_read_status()` found.
    pub status: PhyStatus,
    /// `phydev->autoneg_complete`.
    pub aneg_complete: bool,
}

/// A step whose failure Linux does not check (a `void` helper, an
/// ignored return): reported, and only a vanished device stops.
fn ign<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>, r: Result<()>) -> Result<()> {
    match r {
        Err(Error::Gone) => Err(Error::Gone),
        r => {
            hw::ignore(hw.hal, Wait::ExtPhyStep, r);
            Ok(())
        }
    }
}

impl ExtPhy {
    /// `tg3_mdio_init()`'s bus registration for the PHY at `phy.addr`:
    /// reset it if `BMCR` cannot be read or says powered down ("it does
    /// not ensure the PHY is powered up before accessing the PHY ID
    /// registers"), read its id (all ones: `-ENODEV`, "No PHY devices"),
    /// bind the driver and read its abilities.
    pub async fn attach<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<Self> {
        match phy.read(hw, None, MII_BMCR).await {
            Err(Error::Gone) => return Err(Error::Gone),
            Ok(v) if v & BMCR_PDOWN == 0 => {}
            _ => ign(hw, phy.bmcr_reset(hw, None).await)?,
        }
        let id1 = phy.read(hw, None, MII_PHYSID1).await?;
        let id2 = phy.read(hw, None, MII_PHYSID2).await?;
        let id = eth::mii::phy_id(id1, id2);
        if id & 0x1fff_ffff == 0x1fff_ffff {
            hw.present()?;
            return Err(Unsupported::NoPhy.into());
        }
        let driver = Driver::bind(id);
        let bmsr = phy.read(hw, None, MII_BMSR).await?;
        let estatus = if bmsr & BMSR_ESTATEN != 0 {
            phy.read(hw, None, MII_ESTATUS).await?
        } else {
            0
        };
        Ok(Self {
            id,
            driver,
            attach: wp::attach(driver),
            supported: wp::abilities(bmsr, estatus),
            gigabit: bmsr & BMSR_ESTATEN != 0,
            status: PhyStatus::default(),
            aneg_complete: false,
        })
    }

    /// `tg3_mdio_config_5785()`.
    pub fn config_5785<H: Sleep + Diag + ?Sized, M: Mmio>(&self, hw: &Hw<'_, H, M>, r: Rgmii) {
        let Some(led) = self.attach.led_modes else {
            return;
        };
        let c = wp::config_5785(
            led,
            self.attach.interface,
            r,
            hw.r(MAC_PHYCFG1),
            hw.r(MAC_EXT_RGMII_MODE),
        );
        hw.w(MAC_PHYCFG2, c.phycfg2);
        hw.w(MAC_PHYCFG1, c.phycfg1);
        if let Some(m) = c.ext_rgmii {
            hw.w(MAC_EXT_RGMII_MODE, m);
        }
    }

    /// `tg3_phy_init()`: reset the PHY (`tg3_bmcr_reset()`, its result
    /// unchecked), `phy_init_hw()` (the driver's `config_init` and
    /// `config_intr` with interrupts off), and cap the speed to the
    /// interface (`phy_set_max_speed()`).
    pub async fn init<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        ten_100_only: bool,
    ) -> Result<()> {
        ign(hw, phy.bmcr_reset(hw, None).await)?;
        match self.driver {
            Driver::Bcm50610 | Driver::Bcm50610M | Driver::Bcm57780 => {
                self.bcm54xx_config_init(hw, phy).await?;
                // bcm_phy_config_intr(), interrupts disabled.
                let ecr = phy.read(hw, None, BCM54XX_ECR).await?;
                phy.write(hw, None, BCM54XX_ECR, ecr | BCM54XX_ECR_IM)
                    .await?;
                phy.read(hw, None, BCM54XX_ISR).await?;
            }
            Driver::BcmAc131 => {
                self.fet_config_init(hw, phy).await?;
                // brcm_fet_config_intr(), interrupts disabled.
                let r = phy.read(hw, None, FET_INTREG).await?;
                phy.write(hw, None, FET_INTREG, r | FET_IR_MASK).await?;
                phy.read(hw, None, FET_INTREG).await?;
            }
            Driver::Rtl8211C => {
                // rtl8211c_config_init(): "RTL8211C has an issue when
                // operating in Gigabit slave mode".
                let v = phy.read(hw, None, MII_CTRL1000).await?;
                let n = v | CTL1000_ENABLE_MASTER | CTL1000_AS_MASTER;
                if n != v {
                    phy.write(hw, None, MII_CTRL1000, n).await?;
                }
            }
            Driver::Rtl8211 | Driver::Rtl8201Cp | Driver::Generic => {}
        }
        self.supported = wp::cap_speed(
            self.supported,
            wp::max_gigabit(self.attach.interface, ten_100_only),
        );
        hw.present()
    }

    /// `bcm_phy_read_exp()` (the selector restored to 0 after).
    async fn exp_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        r: u16,
    ) -> Result<u16> {
        phy.write(hw, None, BCM54XX_EXP_SEL, r).await?;
        let v = phy.read(hw, None, BCM54XX_EXP_DATA).await?;
        ign(hw, phy.write(hw, None, BCM54XX_EXP_SEL, 0).await)?;
        Ok(v)
    }

    /// `bcm_phy_read_shadow()`.
    async fn shadow_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        sh: u16,
    ) -> Result<u16> {
        phy.write(hw, None, BCM54XX_SHD, (sh & 0x1f) << 10).await?;
        Ok(phy.read(hw, None, BCM54XX_SHD).await? & 0x3ff)
    }

    /// `bcm_phy_write_shadow()`.
    async fn shadow_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        sh: u16,
        v: u16,
    ) -> Result<()> {
        phy.write(
            hw,
            None,
            BCM54XX_SHD,
            BCM54XX_SHD_WRITE | ((sh & 0x1f) << 10) | (v & 0x3ff),
        )
        .await
    }

    /// `bcm54xx_config_init()` for the BCM50610, BCM50610M and BCM57780.
    async fn bcm54xx_config_init<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        let flags = self.attach.flags;
        let b50610 = matches!(self.driver, Driver::Bcm50610 | Driver::Bcm50610M);
        // "Mask interrupts globally." / "Unmask events we are interested in."
        let ecr = phy.read(hw, None, BCM54XX_ECR).await?;
        phy.write(hw, None, BCM54XX_ECR, ecr | BCM54XX_ECR_IM)
            .await?;
        phy.write(
            hw,
            None,
            BCM54XX_IMR,
            !(BCM54XX_INT_DUPLEX | BCM54XX_INT_SPEED | BCM54XX_INT_LINK),
        )
        .await?;
        if b50610 && flags.contains(BrcmFlags::CLEAR_RGMII_MODE) {
            ign(hw, Self::shadow_write(hw, phy, SHD_RGMII_MODE, 0).await)?;
        }
        let r = self.adjust_rxrefclk(hw, phy).await;
        ign(hw, r)?;
        if b50610 {
            self.config_clock_delay(hw, phy).await?;
        }
        let r = self.phydsp_config(hw, phy).await;
        ign(hw, r)?;
        // LED1/LED3 multicolour link/activity (not on an SFP).
        let leds = (LED_SRC_MULTICOLOR1 << 4) | LED_SRC_MULTICOLOR1;
        ign(hw, Self::shadow_write(hw, phy, SHD_LEDS1, leds).await)?;
        ign(
            hw,
            phy.dsp_write(hw, None, EXP_MULTICOLOR, LED_MULTICOLOR_IN_PHASE)
                .await,
        )?;
        // bcm_phy_enable_jumbo()
        let v = phy.auxctl_read(hw, None, AUXCTL_SHDWSEL_AUXCTL).await?;
        phy.auxctl_write(hw, None, AUXCTL_SHDWSEL_AUXCTL, v | AUXCTL_ACTL_EXT_PKT_LEN)
            .await?;
        let ecr = phy.read(hw, None, BCM54XX_ECR).await?;
        if ecr & BCM54XX_ECR_FIFOE == 0 {
            phy.write(hw, None, BCM54XX_ECR, ecr | BCM54XX_ECR_FIFOE)
                .await?;
        }
        // "Acknowledge any left over interrupt and charge the device for
        // wake-up."
        Self::exp_read(hw, phy, WOL_INT_STATUS).await?;
        Ok(())
    }

    /// `bcm54xx_adjust_rxrefclk()`: the 125 MHz reference clock and the
    /// auto power-down shadows (`BRCM_PHY_REV()` is the bound driver's
    /// revision, always 0 here, so the BCM50610 rev 3 branch never runs).
    async fn adjust_rxrefclk<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        let flags = self.attach.flags;
        let orig = Self::shadow_read(hw, phy, SHD_SCR3).await?;
        let mut v = orig;
        let mut clk125en = true;
        if flags.contains(BrcmFlags::RX_REFCLK_UNUSED) {
            // "Here, bit 0 _enables_ CLK125 when set"
            v &= !SHD_SCR3_DEF_CLK125;
            clk125en = false;
        }
        let apd = !clk125en || flags.contains(BrcmFlags::AUTO_PWRDWN_ENABLE);
        if apd {
            v &= !SHD_SCR3_DLLAPD_DIS;
        } else {
            v |= SHD_SCR3_DLLAPD_DIS;
        }
        if flags.contains(BrcmFlags::DIS_TXCRXC_NOENRGY) {
            v |= SHD_SCR3_TRDDAPD;
        }
        if v != orig {
            Self::shadow_write(hw, phy, SHD_SCR3, v).await?;
        }
        let orig = Self::shadow_read(hw, phy, SHD_APD).await?;
        let v = if apd {
            orig | SHD_APD_EN
        } else {
            orig & !SHD_APD_EN
        };
        if v != orig {
            Self::shadow_write(hw, phy, SHD_APD, v).await?;
        }
        Ok(())
    }

    /// `bcm54xx_config_clock_delay()` on an RGMII link: no RXC-RXD skew,
    /// no internal TX clock delay.
    async fn config_clock_delay<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        let rgmii = matches!(self.attach.interface, Interface::Rgmii);
        let mut v = phy.auxctl_read(hw, None, AUXCTL_SHDWSEL_MISC).await? | AUXCTL_MISC_WREN;
        if rgmii {
            v &= !AUXCTL_MISC_RGMII_SKEW_EN;
        }
        phy.auxctl_write(hw, None, AUXCTL_SHDWSEL_MISC, v).await?;
        let mut v = Self::shadow_read(hw, phy, SHD_CLK_CTL).await?;
        if rgmii {
            v &= !SHD_CLK_CTL_GTXCLK_EN;
        }
        Self::shadow_write(hw, phy, SHD_CLK_CTL, v).await
    }

    /// `bcm54xx_phydsp_config()`: with the SMDSP clock on, the BCM50610's
    /// interop fix (and its A0 workaround: Linux compares the bound
    /// driver's id, so every BCM50610 takes it) or the BCM57780's
    /// oscillator bit.
    async fn phydsp_config<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        phy.auxctl_write(
            hw,
            None,
            AUXCTL_SHDWSEL_AUXCTL,
            AUXCTL_ACTL_SMDSP_ENA | AUXCTL_ACTL_TX_6DB,
        )
        .await?;
        let r = async {
            match self.driver {
                Driver::Bcm50610 | Driver::Bcm50610M => {
                    // "Clear bit 9 to fix a phy interop issue."
                    phy.dsp_write(hw, None, EXP_EXP08, EXP_EXP08_RJCT_2MHZ)
                        .await?;
                    if self.driver == Driver::Bcm50610 {
                        // bcm50610_a0_workaround()
                        phy.dsp_write(
                            hw,
                            None,
                            EXP_AADJ1CH0,
                            EXP_AADJ1CH0_SWP_ABCD_OEN | EXP_AADJ1CH0_SWSEL_THPF,
                        )
                        .await?;
                        phy.dsp_write(hw, None, EXP_AADJ1CH3, EXP_AADJ1CH3_ADCCKADJ)
                            .await?;
                        phy.dsp_write(hw, None, EXP_EXP75, EXP_EXP75_VDACCTRL)
                            .await?;
                        phy.dsp_write(hw, None, EXP_EXP96, EXP_EXP96_MYST).await?;
                        phy.dsp_write(hw, None, EXP_EXP97, EXP_EXP97_MYST).await?;
                    }
                }
                Driver::Bcm57780 => {
                    let v = Self::exp_read(hw, phy, EXP_EXP75).await?;
                    phy.dsp_write(hw, None, EXP_EXP75, v | EXP_EXP75_CM_OSC)
                        .await?;
                }
                _ => {}
            }
            Ok(())
        }
        .await;
        // "Disable the SMDSP clock" either way; the first error wins.
        let r2 = phy
            .auxctl_write(hw, None, AUXCTL_SHDWSEL_AUXCTL, AUXCTL_ACTL_TX_6DB)
            .await;
        r.and(r2)
    }

    /// `brcm_fet_config_init()` for the BCMAC131.
    async fn fet_config_init<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
    ) -> Result<()> {
        phy.write(hw, None, MII_BMCR, BMCR_RESET).await?;
        // "the PHY needs up to 1us to complete a reset, build some slack here"
        hw.delay(hw.t.fet_reset).await;
        // "We ignore -EIO here" (the turnaround the MDIO controller misses).
        match phy.read(hw, None, MII_BMCR).await {
            Err(Error::Gone) => return Err(Error::Gone),
            r => hw::ignore(hw.hal, Wait::ExtPhyStep, r),
        }
        // "Read to clear status bits"
        phy.read(hw, None, FET_INTREG).await?;
        phy.write(
            hw,
            None,
            FET_INTREG,
            FET_IR_DUPLEX_EN | FET_IR_SPEED_EN | FET_IR_LINK_EN | FET_IR_ENABLE | FET_IR_MASK,
        )
        .await?;
        // "Enable shadow register access"
        let test = phy.read(hw, None, FET_BRCMTEST).await?;
        phy.write(hw, None, FET_BRCMTEST, test | FET_BT_SRE).await?;
        let r = async {
            // "Set the LED mode"
            let v = phy.read(hw, None, FET_SHDW_AUXMODE4).await?;
            let n = (v & !FET_SHDW_AM4_LED_MASK) | FET_SHDW_AM4_LED_MODE1;
            if n != v {
                phy.write(hw, None, FET_SHDW_AUXMODE4, n).await?;
            }
            // "Enable auto MDIX"
            let v = phy.read(hw, None, FET_SHDW_MISCCTRL).await?;
            if v & FET_SHDW_MC_FAME == 0 {
                phy.write(hw, None, FET_SHDW_MISCCTRL, v | FET_SHDW_MC_FAME)
                    .await?;
            }
            if self.attach.flags.contains(BrcmFlags::AUTO_PWRDWN_ENABLE) {
                // "Enable auto power down"
                let v = phy.read(hw, None, FET_SHDW_AUXSTAT2).await?;
                if v & FET_SHDW_AS2_APDE == 0 {
                    phy.write(hw, None, FET_SHDW_AUXSTAT2, v | FET_SHDW_AS2_APDE)
                        .await?;
                }
            }
            Ok(())
        }
        .await;
        // "Disable shadow register access"
        let r2 = phy.write(hw, None, FET_BRCMTEST, test).await;
        r.and(r2)
    }

    /// The modes and PAUSE bits phylib advertises: the configuration's
    /// modes within `supported`, and PAUSE as `phy_support_asym_pause()`
    /// leaves it (both bits) for the default full flow control, else as
    /// `phy_set_asym_pause()` maps the request.
    #[must_use]
    pub fn advertising(&self, cfg: &LinkConfig) -> (Advertise, u16) {
        let modes = Advertise(cfg.advertising.0 & self.supported.0);
        let p = match cfg.flowctrl {
            FcMode::Full => ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM,
            fc => pause::advertise(fc),
        };
        (modes, p)
    }

    /// `phy_start_aneg()` → `genphy_config_aneg()` (with autonegotiation
    /// off below gigabit, `genphy_setup_forced()`), and on the RTL8211 its
    /// driver's extra writes (`rtl8211_config_aneg()`).
    pub async fn config_aneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        cfg: &LinkConfig,
    ) -> Result<()> {
        if !cfg.autoneg && cfg.speed != Speed::M1000 {
            let v = phy.read(hw, None, MII_BMCR).await?;
            let n = (v & (BMCR_LOOPBACK | BMCR_ISOLATE | BMCR_PDOWN))
                | wp::bmcr_fixed(cfg.speed, cfg.duplex);
            if n != v {
                phy.write(hw, None, MII_BMCR, n).await?;
            }
        } else {
            let (modes, p) = if cfg.autoneg {
                self.advertising(cfg)
            } else {
                // Forced gigabit: advertise that one mode.
                let m = if cfg.duplex == Duplex::Full {
                    Advertise::FULL_1000
                } else {
                    Advertise::HALF_1000
                };
                (Advertise(m.0 & self.supported.0), 0)
            };
            // genphy_config_advert()
            let mut changed = false;
            let adv = phy.read(hw, None, MII_ADVERTISE).await?;
            let mask =
                ADVERTISE_ALL | ADVERTISE_100BASE4 | ADVERTISE_PAUSE_CAP | ADVERTISE_PAUSE_ASYM;
            let n = (adv & !mask) | wp::mii_adv(modes, p);
            if n != adv {
                phy.write(hw, None, MII_ADVERTISE, n).await?;
                changed = true;
            }
            let bmsr = phy.read(hw, None, MII_BMSR).await?;
            if bmsr & BMSR_ESTATEN != 0 {
                let c = phy.read(hw, None, MII_CTRL1000).await?;
                let mask = ADVERTISE_1000FULL | ADVERTISE_1000HALF;
                let n = (c & !mask) | modes.ctrl1000();
                if n != c {
                    phy.write(hw, None, MII_CTRL1000, n).await?;
                    changed = true;
                }
            }
            // genphy_check_and_restart_aneg()
            let bmcr = phy.read(hw, None, MII_BMCR).await?;
            if changed || bmcr & BMCR_ANENABLE == 0 || bmcr & BMCR_ISOLATE != 0 {
                let n = (bmcr & !BMCR_ISOLATE) | BMCR_ANENABLE | BMCR_ANRESTART;
                phy.write(hw, None, MII_BMCR, n).await?;
            }
        }
        if self.driver == Driver::Rtl8211 {
            // "Quirk was copied from vendor driver. Unfortunately it
            // includes no description of the magic numbers."
            let (a, b) = if cfg.speed == Speed::M100 && !cfg.autoneg {
                (0x2138, 0x0260)
            } else {
                (0x2108, 0x0000)
            };
            phy.write(hw, None, RTL8211_MAGIC_17, a).await?;
            phy.write(hw, None, RTL8211_MAGIC_0E, b).await?;
        }
        Ok(())
    }

    /// `genphy_read_status()` (polling mode): the link from `BMCR`/`BMSR`
    /// (`genphy_update_link()`), and when it is not simply still up, the
    /// partner's modes and the resolution, or the forced mode.
    pub async fn read_status<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        phy: &Phy,
        cfg: &LinkConfig,
    ) -> Result<PhyStatus> {
        let old = self.status.link;
        let bmcr = phy.read(hw, None, MII_BMCR).await?;
        let mut st = 0;
        if bmcr & BMCR_ANRESTART == 0 {
            // "The link state is latched low so that momentary link drops
            // can be detected. Do not double-read the status in polling
            // mode ... except if the link was already down."
            if !old {
                st = phy.read(hw, None, MII_BMSR).await?;
            }
            if st & BMSR_LSTATUS == 0 {
                st = phy.read(hw, None, MII_BMSR).await?;
            }
        }
        let mut link = st & BMSR_LSTATUS != 0;
        self.aneg_complete = st & BMSR_ANEGCOMPLETE != 0;
        if cfg.autoneg && !self.aneg_complete {
            link = false;
        }
        if cfg.autoneg && old && link {
            return Ok(self.status);
        }
        let mut s = PhyStatus {
            link,
            ..PhyStatus::default()
        };
        if cfg.autoneg {
            if self.aneg_complete {
                let stat1000 = if self.gigabit {
                    let v = phy.read(hw, None, MII_STAT1000).await?;
                    if v & LPA_1000MSFAIL != 0 {
                        // "Master/Slave resolution failed": -ENOLINK.
                        phy.read(hw, None, MII_CTRL1000).await?;
                        s.link = false;
                        self.status = s;
                        return Ok(s);
                    }
                    v
                } else {
                    0
                };
                let lpa = phy.read(hw, None, MII_LPA).await?;
                let (ours, _) = self.advertising(cfg);
                if let Some((sp, d)) = wp::resolve(ours, wp::partner(lpa, stat1000)) {
                    s.speed = Some(sp);
                    s.duplex = Some(d);
                    s.rmt_pause = wp::partner_pause(lpa, d);
                }
            }
        } else {
            let (sp, d) = wp::fixed(phy.read(hw, None, MII_BMCR).await?);
            s.speed = Some(sp);
            s.duplex = Some(d);
        }
        self.status = s;
        Ok(s)
    }
}
