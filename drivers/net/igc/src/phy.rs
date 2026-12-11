//! The I225's internal 2.5GBASE-T PHY (a MaxLinear/Intel GPY211): `MDIC`
//! access under the `PHY0` semaphore, Clause-45 MMD registers through the
//! Clause-22 `MMDAC`/`MMDAAD` window, identification, the hardware reset
//! with its `PHPM.RST_COMP` handshake, the 10/100/1000/2500 autoneg
//! advertisement, forced speed/duplex, link polling and power (Linux
//! `igc_phy.c`: `igc_read_phy_reg_mdic()`, `igc_write_phy_reg_mdic()`,
//! `__igc_access_xmdio_reg()`, `igc_read_phy_reg_gpy()`,
//! `igc_write_phy_reg_gpy()`, `igc_get_phy_id()`, `igc_phy_hw_reset()`,
//! `igc_check_reset_block()`, `igc_phy_setup_autoneg()`,
//! `igc_copper_link_autoneg()`, `igc_force_speed_duplex()`,
//! `igc_phy_has_link()`, `igc_power_up_phy_copper()`,
//! `igc_power_down_phy_copper()`, `igc_check_downshift()`,
//! `igc_read_phy_fw_version()`; `igc_base.c` `igc_init_phy_params_base()`).
//!
//! A register is named by a `u32`: the low 16 bits are the register, the
//! high 16 the MMD (`GPY_MMD_MASK`); MMD 0 is a plain Clause-22 access.
//! Each Clause-22 transaction takes and releases the semaphore on its own,
//! so an MMD access is five of them, exactly as Linux sequences it.

use hw::{Diag, Mmio, Sleep, wait};

use crate::ctx::Hw;
use crate::error::{Error, Invalid, Wait};
use crate::mac::FcMode;
use intel_eth::mdic::Mdic;

use crate::ctx::Semaphore;
use crate::error::Vocab;
use crate::regs::{CTRL, MANC, Manc, PHPM, Phpm, swfw};

/// PHY registers (`PHY_*`, `IGC_MMDAC`, `IGC_MMDAAD`, `IGC_GPHY_VERSION`,
/// `IGC_ANEG_*`).
pub mod reg {
    use eth::mii;
    use eth::mmd;

    /// Control (`PHY_CONTROL`, `MII_BMCR`).
    pub const CONTROL: u32 = mii::MII_BMCR as u32;
    /// Status (`PHY_STATUS`, `MII_BMSR`).
    pub const STATUS: u32 = mii::MII_BMSR as u32;
    /// Id word 1 (`PHY_ID1`).
    pub const ID1: u32 = mii::MII_PHYSID1 as u32;
    /// Id word 2 (`PHY_ID2`).
    pub const ID2: u32 = mii::MII_PHYSID2 as u32;
    /// Autoneg advertisement (`PHY_AUTONEG_ADV`, `MII_ADVERTISE`).
    pub const AUTONEG_ADV: u32 = mii::MII_ADVERTISE as u32;
    /// Link partner ability (`PHY_LP_ABILITY`, `MII_LPA`).
    pub const LP_ABILITY: u32 = mii::MII_LPA as u32;
    /// 1000BASE-T control (`PHY_1000T_CTRL`, `MII_CTRL1000`).
    pub const CTRL_1000T: u32 = mii::MII_CTRL1000 as u32;
    /// 1000BASE-T status (`PHY_1000T_STATUS`, `MII_STAT1000`).
    pub const STATUS_1000T: u32 = mii::MII_STAT1000 as u32;
    /// MMD access control (`IGC_MMDAC`, `MII_MMD_CTRL`).
    pub const MMDAC: u32 = mii::MII_MMD_CTRL as u32;
    /// MMD access address/data (`IGC_MMDAAD`, `MII_MMD_DATA`).
    pub const MMDAAD: u32 = mii::MII_MMD_DATA as u32;
    /// gPHY firmware version (`IGC_GPHY_VERSION`).
    pub const GPHY_VERSION: u32 = 0x1E;
    /// `MAX_PHY_REG_ADDRESS`.
    pub const MAX_ADDRESS: u32 = intel_eth::mdic::MAX_PHY_REG_ADDRESS;
    /// The auto-negotiation MMD (`STANDARD_AN_REG_MASK`).
    pub const MMD_AN: u32 = mmd::MDIO_MMD_AN as u32;
    /// `MMD_DEVADDR_SHIFT`.
    pub const MMD_SHIFT: u32 = 16;
    /// MULTI-GBASE-T AN control, 7.32 (`IGC_ANEG_MULTIGBT_AN_CTRL`).
    pub const ANEG_MULTIGBT_AN_CTRL: u16 = mmd::MDIO_AN_10GBT_CTRL;
    /// EEE advertisement 1, 7.60 (`IGC_ANEG_EEE_AB1`).
    pub const ANEG_EEE_AB1: u16 = mmd::MDIO_AN_EEE_ADV;
    /// EEE link-partner ability 1, 7.61 (`IGC_ANEG_EEE_LP_AB1`).
    pub const ANEG_EEE_LP_AB1: u16 = mmd::MDIO_AN_EEE_LPABLE;
    /// EEE advertisement 2, 7.62 (`IGC_ANEG_EEE_AB2`).
    pub const ANEG_EEE_AB2: u16 = mmd::MDIO_AN_EEE_ADV2;
    /// EEE link-partner ability 2, 7.63 (`IGC_ANEG_EEE_LP_AB2`).
    pub const ANEG_EEE_LP_AB2: u16 = mmd::MDIO_AN_EEE_LPABLE2;

    /// The register name for `reg` in MMD `dev`
    /// (`dev << MMD_DEVADDR_SHIFT | reg`).
    #[inline]
    #[must_use]
    pub const fn mmd(dev: u32, reg: u16) -> u32 {
        (dev << MMD_SHIFT) | reg as u32
    }
}

/// `ADVERTISE_*`: the speed/duplex bits `autoneg_advertised` is made of.
pub mod advertise {
    /// 10 half.
    pub const HALF_10: u16 = 0x0001;
    /// 10 full.
    pub const FULL_10: u16 = 0x0002;
    /// 100 half.
    pub const HALF_100: u16 = 0x0004;
    /// 100 full.
    pub const FULL_100: u16 = 0x0008;
    /// 1000 half ("Not used, just FYI").
    pub const HALF_1000: u16 = 0x0010;
    /// 1000 full.
    pub const FULL_1000: u16 = 0x0020;
    /// 2500 half ("Not used, just FYI").
    pub const HALF_2500: u16 = 0x0040;
    /// 2500 full.
    pub const FULL_2500: u16 = 0x0080;
    /// `IGC_ALL_SPEED_DUPLEX_2500` = `AUTONEG_ADVERTISE_SPEED_DEFAULT_2500`
    /// (0xAF), what `igc_probe()` advertises.
    pub const ALL_2500: u16 = HALF_10 | FULL_10 | HALF_100 | FULL_100 | FULL_1000 | FULL_2500;
}

/// `enum igc_forced_speed_duplex`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ForcedSpeedDuplex {
    /// `IGC_FORCED_10H`.
    Half10,
    /// `IGC_FORCED_10F`.
    Full10,
    /// `IGC_FORCED_100H`.
    Half100,
    /// `IGC_FORCED_100F`.
    Full100,
}

impl ForcedSpeedDuplex {
    /// Half duplex? (`igc_config_fc_after_link_up()` turns flow control
    /// off for these.)
    #[must_use]
    pub const fn is_half(self) -> bool {
        matches!(self, Self::Half10 | Self::Half100)
    }
    /// 100 Mb/s?
    #[must_use]
    pub const fn is_100(self) -> bool {
        matches!(self, Self::Half100 | Self::Full100)
    }
}

/// `igc_force_speed_duplex()`'s `PHY_CONTROL`: clear speed, duplex,
/// autoneg enable and restart; set the forced speed and duplex.
#[inline]
#[must_use]
pub const fn forced_phy_ctrl(current: u16, f: ForcedSpeedDuplex) -> u16 {
    let mut c = current
        & !((eth::mii::BMCR_SPEED1000 | eth::mii::BMCR_SPEED100)
            | eth::mii::BMCR_FULLDPLX
            | eth::mii::BMCR_ANENABLE
            | eth::mii::BMCR_ANRESTART);
    if f.is_100() {
        c |= eth::mii::BMCR_SPEED100;
    }
    if !f.is_half() {
        c |= eth::mii::BMCR_FULLDPLX;
    }
    c
}

/// The three advertisement registers `igc_phy_setup_autoneg()` writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AutonegRegs {
    /// `PHY_AUTONEG_ADV` (4).
    pub adv: u16,
    /// `PHY_1000T_CTRL` (9).
    pub ctrl_1000t: u16,
    /// MULTI-GBASE-T AN control (7.32).
    pub multigbt: u16,
}

/// `igc_phy_setup_autoneg()` as a function: from the registers as read
/// and `advertised` (already masked), clear the 10/100/1000 speed bits,
/// set the requested ones (never 1000 or 2500 half: "request denied"),
/// set or clear 2500 full, then the pause bits for `fc`. Bits Linux
/// leaves alone stay. `fc == Default` is `-IGC_ERR_CONFIG` ("Flow control
/// param set incorrectly"): it is resolved to `Full` before this runs.
#[inline]
pub const fn autoneg_regs(read: AutonegRegs, advertised: u16, fc: FcMode) -> AutonegRegs {
    let mut adv = read.adv
        & !(eth::mii::ADVERTISE_100FULL
            | eth::mii::ADVERTISE_100HALF
            | eth::mii::ADVERTISE_10FULL
            | eth::mii::ADVERTISE_10HALF);
    let mut c1000 =
        read.ctrl_1000t & !(eth::mii::ADVERTISE_1000HALF | eth::mii::ADVERTISE_1000FULL);
    let mut mg = read.multigbt;
    if advertised & advertise::HALF_10 != 0 {
        adv |= eth::mii::ADVERTISE_10HALF;
    }
    if advertised & advertise::FULL_10 != 0 {
        adv |= eth::mii::ADVERTISE_10FULL;
    }
    if advertised & advertise::HALF_100 != 0 {
        adv |= eth::mii::ADVERTISE_100HALF;
    }
    if advertised & advertise::FULL_100 != 0 {
        adv |= eth::mii::ADVERTISE_100FULL;
    }
    if advertised & advertise::FULL_1000 != 0 {
        c1000 |= eth::mii::ADVERTISE_1000FULL;
    }
    if advertised & advertise::FULL_2500 != 0 {
        mg |= eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G;
    } else {
        mg &= !eth::mmd::MDIO_AN_10GBT_CTRL_ADV2_5G;
    }
    // "there really isn't a way to advertise that we are capable of Rx
    // Pause ONLY, we will advertise that we support both symmetric and
    // asymmetric Rx PAUSE" and trim later.
    adv &= !(eth::mii::ADVERTISE_PAUSE_ASYM | eth::mii::ADVERTISE_PAUSE_CAP);
    adv |= intel_eth::fc::advertisement(fc);
    AutonegRegs {
        adv,
        ctrl_1000t: c1000,
        multigbt: mg,
    }
}

/// The integrated PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    /// MDIO address (`phy->addr`, never set by igc: 0).
    pub addr: u8,
    /// `PHY_ID1 << 16 | PHY_ID2 & PHY_REVISION_MASK`.
    pub id: u32,
    /// `PHY_ID2 & 0xF`.
    pub revision: u8,
    /// What to advertise (`ADVERTISE_*`); 0 = everything in `autoneg_mask`.
    pub autoneg_advertised: u16,
    /// What the PHY can advertise (`AUTONEG_ADVERTISE_SPEED_DEFAULT_2500`).
    pub autoneg_mask: u16,
    /// `igc_check_downshift()`: "speed downshift not supported", always
    /// false.
    pub speed_downgraded: bool,
}

impl Default for Phy {
    fn default() -> Self {
        Self::new()
    }
}

impl Phy {
    /// `igc_init_phy_params_base()`'s defaults.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            addr: 0,
            id: 0,
            revision: 0,
            autoneg_advertised: advertise::ALL_2500,
            autoneg_mask: advertise::ALL_2500,
            speed_downgraded: false,
        }
    }

    // --- MDIC (semaphore held by the caller) ---

    /// The MDIC transaction for this PHY (`igc_read_phy_reg_mdic()` /
    /// `igc_write_phy_reg_mdic()`): Linux sleeps one poll before the first
    /// `READY` read ("Poll the ready bit to see if the MDI read
    /// completed"), so does this.
    fn mdic<H: ?Sized, M>(&self, hw: &Hw<'_, H, M>) -> Mdic<Vocab> {
        Mdic::new(self.addr, hw.t.mdic).settle_first()
    }

    // --- GPY access ---

    /// One Clause-22 transaction under its own `PHY0` semaphore hold.
    async fn c22<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::PHY0_SM)
            .await?;
        let mdic = self.mdic(hw);
        let r = match write {
            None => mdic.read(hw.hal, hw.regs, offset).await,
            Some(d) => mdic.write(hw.hal, hw.regs, offset, d).await.map(|()| d),
        };
        sem.release_swfw_sync(hw.hal, hw.regs, swfw::PHY0_SM).await;
        r
    }

    /// `__igc_access_xmdio_reg()`: `MMDAC = dev`, `MMDAAD = addr`,
    /// `MMDAC = FUNC_DATA | dev`, the data through `MMDAAD`, then
    /// "Recalibrate the device back to 0".
    async fn xmdio<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        addr: u16,
        dev: u16,
        write: Option<u16>,
    ) -> Result<u16, Error> {
        self.c22(hw, sem, reg::MMDAC, Some(dev)).await?;
        self.c22(hw, sem, reg::MMDAAD, Some(addr)).await?;
        self.c22(
            hw,
            sem,
            reg::MMDAC,
            Some(eth::mii::MII_MMD_CTRL_NOINCR | dev),
        )
        .await?;
        let v = self.c22(hw, sem, reg::MMDAAD, write).await?;
        self.c22(hw, sem, reg::MMDAC, Some(0)).await?;
        Ok(v)
    }

    /// `igc_read_phy_reg_gpy()`: MMD 0 is one Clause-22 read; any other
    /// MMD goes through the `MMDAC`/`MMDAAD` window.
    pub async fn read_reg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
    ) -> Result<u16, Error> {
        let dev = offset >> reg::MMD_SHIFT;
        let r = offset & 0xFFFF;
        if dev > reg::MAX_ADDRESS {
            return Err(Invalid::PhyRegister(offset).into());
        }
        if dev == 0 {
            self.c22(hw, sem, r, None).await
        } else {
            self.xmdio(hw, sem, r as u16, dev as u16, None).await
        }
    }

    /// `igc_write_phy_reg_gpy()`.
    pub async fn write_reg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
        data: u16,
    ) -> Result<(), Error> {
        let dev = offset >> reg::MMD_SHIFT;
        let r = offset & 0xFFFF;
        if dev > reg::MAX_ADDRESS {
            return Err(Invalid::PhyRegister(offset).into());
        }
        if dev == 0 {
            self.c22(hw, sem, r, Some(data)).await.map(|_| ())
        } else {
            self.xmdio(hw, sem, r as u16, dev as u16, Some(data))
                .await
                .map(|_| ())
        }
    }

    // --- identification and reset ---

    /// `igc_get_phy_id()`.
    pub async fn get_phy_id<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let id1 = self.read_reg(hw, sem, reg::ID1).await?;
        hw.sleep(hw.t.phy_id_gap).await;
        let id2 = self.read_reg(hw, sem, reg::ID2).await?;
        self.id = (u32::from(id1) << 16) | u32::from(id2 & 0xFFF0);
        self.revision = (id2 & 0xF) as u8;
        Ok(())
    }

    /// `igc_read_phy_fw_version()`: "NVM image version is reported as
    /// firmware version for i225 device" (PHY register 0x1E).
    pub async fn fw_version<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<u16, Error> {
        self.read_reg(hw, sem, reg::GPHY_VERSION).await
    }

    /// `igc_check_reset_block()`: firmware forbids PHY resets.
    pub fn reset_blocked<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> bool {
        hw.read(MANC).is_set(Manc::BLK_PHY_RST_ON_IDE)
    }

    /// `igc_phy_hw_reset()`: unless firmware blocks it, under the `PHY0`
    /// semaphore pulse `CTRL.PHY_RST` for `reset_delay_us`, then wait for
    /// the internal PHY to report `PHPM.RST_COMP` ("SW should guarantee
    /// 100us for the completion of the PHY reset"); a timeout is only
    /// logged, as in Linux.
    pub async fn hw_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        if Self::reset_blocked(hw) {
            return Ok(());
        }
        sem.acquire_swfw_sync(hw.hal, hw.regs, swfw::PHY0_SM)
            .await?;
        let t = hw.t;
        let _ = hw.read(PHPM);
        let ctrl = hw.read(CTRL);
        hw.write(CTRL, ctrl.with(crate::regs::Ctrl::PHY_RST, 1));
        hw.flush();
        hw.sleep(t.phy_reset_assert).await;
        hw.write(CTRL, ctrl);
        hw.flush();
        hw.sleep(t.phy_reset_settle).await;
        let r = wait::bit(
            hw.hal,
            Wait::PhyResetComplete,
            hw.regs,
            PHPM,
            Phpm::RST_COMP,
            true,
            t.phy_reset_complete,
        )
        .await;
        match r {
            Err(wait::Waited::Gone { .. }) => {
                sem.release_swfw_sync(hw.hal, hw.regs, swfw::PHY0_SM).await;
                return Err(Error::Gone);
            }
            Err(e) => hw::ignore(hw.hal, Wait::PhyResetComplete, Err::<(), _>(Error::from(e))),
            Ok(_) => {}
        }
        hw.sleep(t.phy_reset_settle).await;
        sem.release_swfw_sync(hw.hal, hw.regs, swfw::PHY0_SM).await;
        Ok(())
    }

    // --- link ---

    /// `igc_phy_setup_autoneg()`: read 4, 9 (if 1000 is in the mask) and
    /// 7.32 (if 2500 is), compute ([`autoneg_regs`]), write them back.
    pub async fn setup_autoneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        fc: FcMode,
    ) -> Result<AutonegRegs, Error> {
        self.autoneg_advertised &= self.autoneg_mask;
        let mg_reg = reg::mmd(reg::MMD_AN, reg::ANEG_MULTIGBT_AN_CTRL);
        let mut read = AutonegRegs {
            adv: self.read_reg(hw, sem, reg::AUTONEG_ADV).await?,
            ctrl_1000t: 0,
            multigbt: 0,
        };
        if self.autoneg_mask & advertise::FULL_1000 != 0 {
            read.ctrl_1000t = self.read_reg(hw, sem, reg::CTRL_1000T).await?;
        }
        if self.autoneg_mask & advertise::FULL_2500 != 0 {
            read.multigbt = self.read_reg(hw, sem, mg_reg).await?;
        }
        let w = autoneg_regs(read, self.autoneg_advertised, fc);
        self.write_reg(hw, sem, reg::AUTONEG_ADV, w.adv).await?;
        if self.autoneg_mask & advertise::FULL_1000 != 0 {
            self.write_reg(hw, sem, reg::CTRL_1000T, w.ctrl_1000t)
                .await?;
        }
        if self.autoneg_mask & advertise::FULL_2500 != 0 {
            self.write_reg(hw, sem, mg_reg, w.multigbt).await?;
        }
        Ok(w)
    }

    /// `igc_copper_link_autoneg()`: default an empty advertisement to the
    /// full mask, program it, and restart autonegotiation.
    /// (`autoneg_wait_to_complete` is never set on igc, so no wait.)
    pub async fn copper_link_autoneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        fc: FcMode,
    ) -> Result<(), Error> {
        self.autoneg_advertised &= self.autoneg_mask;
        if self.autoneg_advertised == 0 {
            self.autoneg_advertised = self.autoneg_mask;
        }
        self.setup_autoneg(hw, sem, fc).await?;
        let c = self.read_reg(hw, sem, reg::CONTROL).await?;
        self.write_reg(
            hw,
            sem,
            reg::CONTROL,
            c | eth::mii::BMCR_ANENABLE | eth::mii::BMCR_ANRESTART,
        )
        .await
    }

    /// `igc_force_speed_duplex()`.
    pub async fn force_speed_duplex<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        f: ForcedSpeedDuplex,
    ) -> Result<(), Error> {
        let c = self.read_reg(hw, sem, reg::CONTROL).await?;
        self.write_reg(hw, sem, reg::CONTROL, forced_phy_ctrl(c, f))
            .await
    }

    /// `igc_phy_has_link()`: up to `bound`'s probe count (Linux's `iterations`) times read `PHY_STATUS`
    /// twice ("the link bit being sticky"), stopping at link; on a failed
    /// first read with a non-zero interval, wait and try again.
    pub async fn has_link<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        bound: Option<hw::Bound>,
    ) -> Result<bool, Error> {
        // `None`: one look with no sleeps (`igc_check_for_copper_link()`'s
        // `igc_phy_has_link(hw, 1, 0, ..)`).
        let (iterations, interval) = bound.map_or((1, core::time::Duration::ZERO), |b| {
            (crate::ctrl::attempts(b), b.poll)
        });
        for _ in 0..iterations {
            let first = self.read_reg(hw, sem, reg::STATUS).await;
            if matches!(first, Err(Error::Gone)) {
                return Err(Error::Gone);
            }
            if first.is_err() && !interval.is_zero() {
                hw.sleep(interval).await;
            }
            let s = self.read_reg(hw, sem, reg::STATUS).await?;
            if s & eth::mii::BMSR_LSTATUS != 0 {
                return Ok(true);
            }
            hw.sleep(interval).await;
        }
        Ok(false)
    }

    /// `igc_power_up_phy_copper()`: clear `PHY_CONTROL.POWER_DOWN` ("The
    /// PHY will retain its settings across a power down/up cycle").
    pub async fn power_up<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let c = self.read_reg(hw, sem, reg::CONTROL).await?;
        self.write_reg(hw, sem, reg::CONTROL, c & !eth::mii::BMCR_PDOWN)
            .await
    }

    /// `igc_power_down_phy_copper()`.
    pub async fn power_down<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<(), Error> {
        let c = self.read_reg(hw, sem, reg::CONTROL).await?;
        self.write_reg(hw, sem, reg::CONTROL, c | eth::mii::BMCR_PDOWN)
            .await?;
        hw.sleep(hw.t.power_down_settle).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn advertisement_follows_igc_phy_setup_autoneg() {
        let zero = AutonegRegs {
            adv: 0x0001,
            ctrl_1000t: 0x0300,
            multigbt: 0x4080,
        };
        let w = autoneg_regs(zero, advertise::ALL_2500, FcMode::Full);
        assert_eq!(w.adv, 0x0001 | 0x01E0 | 0x0C00);
        assert_eq!(w.ctrl_1000t, 0x0200);
        assert_eq!(w.multigbt, 0x4080);
        let w = autoneg_regs(
            zero,
            advertise::FULL_100 | advertise::HALF_1000,
            FcMode::TxPause,
        );
        assert_eq!(w.adv, 0x0001 | 0x0100 | 0x0800);
        assert_eq!(w.ctrl_1000t, 0, "1000 half is never advertised");
        assert_eq!(w.multigbt, 0x4000, "2500 cleared when not requested");
        let w = autoneg_regs(zero, advertise::FULL_2500, FcMode::None);
        assert_eq!(w.adv & 0x0C00, 0);
        assert_eq!(advertise::ALL_2500, 0xAF);
        assert_eq!(reg::mmd(7, 0x20), 0x0007_0020);
        assert_eq!(forced_phy_ctrl(0x3340, ForcedSpeedDuplex::Full100), 0x2100);
        assert_eq!(forced_phy_ctrl(0xFFFF, ForcedSpeedDuplex::Half10), !0x3340);
    }
}
