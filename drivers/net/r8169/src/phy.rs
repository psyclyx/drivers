//! The PHY as reached through the MAC: `rtl_writephy()`/`rtl_readphy()`
//! dispatch (`r8169_mdio_*()`, `r8168dp_2_mdio_*()`, `r8168g_mdio_*()`), the
//! `ocp_base` paging state those share with `mac_mcu_write()`, and the
//! phylib helpers `r8169_phy_config.c` is written in (`phy_write_paged()`,
//! `phy_modify_paged()`, `phy_set_bits()`, `r8168d_modify_extpage()`,
//! `r8168d_phy_param()`, `r8168g_phy_param()`, `rtl8125_phy_param()`,
//! `phy_write_mmd()`), plus the little of `genphy` the controller needs.
//!
//! The Realtek PHY driver proper (`drivers/net/phy/realtek/`) is out of
//! scope; link state comes from the MAC's `PHYstatus`.

use hw::{Diag, Mmio, Sleep};

use crate::access::{
    self, dp2_mdio_start, dp2_mdio_stop, eri_clear_bits, eri_set_bits, mdio_read_phyar,
    mdio_write_phyar, phy_ocp_read, phy_ocp_write,
};
use crate::ctx::Hw;
use crate::error::{Error, Wait};
use crate::fw::FwAccess;
use eth::{mii, mmd};

use crate::quirks::{MacVersion, PhyAccess};
use crate::regs::OCP_STD_PHY_BASE;

/// The Realtek PHY page-select register (`0x1f`; Linux `phy_select_page()`
/// through `rtl8168g_mdio_*`/`RTL_PHY_PAGE`).
pub const PHY_PAGE: u8 = 0x1f;

/// The PHY access component: which protocol, and the `ocp_base` page the
/// 8168g+ protocol keeps (`tp->ocp_base`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    ver: MacVersion,
    access: PhyAccess,
    /// `tp->ocp_base`: the GPHY OCP page `0x1f` selects, `OCP_STD_PHY_BASE`
    /// for the standard registers. Shared with `mac_mcu_write()`.
    pub ocp_base: u16,
}

impl Phy {
    /// For `ver`, at the standard page (`rtl_init_one()`:
    /// `tp->ocp_base = OCP_STD_PHY_BASE`).
    #[must_use]
    pub const fn new(ver: MacVersion) -> Self {
        Self {
            ver,
            access: crate::chip::Chip::of(ver).phy_access,
            ocp_base: OCP_STD_PHY_BASE,
        }
    }

    /// The protocol in use.
    #[must_use]
    pub const fn access(&self) -> PhyAccess {
        self.access
    }

    /// "At least one firmware doesn't reset tp->ocp_base"
    /// (`r8169_apply_firmware()`).
    pub fn reset_ocp_base(&mut self) {
        self.ocp_base = OCP_STD_PHY_BASE;
    }

    /// `rtl_writephy(tp, location, val)`.
    pub async fn write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
        value: u16,
    ) -> Result<(), Error> {
        match self.access {
            PhyAccess::Phyar => mdio_write_phyar(hw, reg, value).await,
            PhyAccess::Dp2 => {
                dp2_mdio_start(hw);
                let r = mdio_write_phyar(hw, reg, value).await;
                dp2_mdio_stop(hw);
                r
            }
            PhyAccess::GphyOcp => self.r8168g_mdio_write(hw, reg, value).await,
        }
    }

    /// `rtl_readphy(tp, location)`.
    pub async fn read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
    ) -> Result<u16, Error> {
        match self.access {
            PhyAccess::Phyar => mdio_read_phyar(hw, reg).await,
            PhyAccess::Dp2 => {
                // Work around issue with chip reporting wrong PHY ID.
                if reg == mii::MII_PHYSID2 {
                    return Ok(0xc912);
                }
                dp2_mdio_start(hw);
                let r = mdio_read_phyar(hw, reg).await;
                dp2_mdio_stop(hw);
                r
            }
            PhyAccess::GphyOcp => self.r8168g_mdio_read(hw, reg).await,
        }
    }

    /// `r8168g_mdio_write()`: `0x1f` selects the OCP page; other registers
    /// map to `ocp_base + reg * 2` (minus `0x10` registers off the standard
    /// page); writing `BMCR` on `VER_40` runs `rtl8168g_phy_suspend_quirk()`.
    async fn r8168g_mdio_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
        value: u16,
    ) -> Result<(), Error> {
        if reg == PHY_PAGE {
            self.ocp_base = if value != 0 {
                value << 4
            } else {
                OCP_STD_PHY_BASE
            };
            return Ok(());
        }
        if self.ocp_base == OCP_STD_PHY_BASE && reg == mii::MII_BMCR {
            self.rtl8168g_phy_suspend_quirk(hw, value).await?;
        }
        phy_ocp_write(hw, self.ocp_reg(reg), value).await
    }

    /// `r8168g_mdio_read()`.
    async fn r8168g_mdio_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
    ) -> Result<u16, Error> {
        if reg == PHY_PAGE {
            return Ok(if self.ocp_base == OCP_STD_PHY_BASE {
                0
            } else {
                self.ocp_base >> 4
            });
        }
        phy_ocp_read(hw, self.ocp_reg(reg)).await
    }

    /// The GPHY OCP address of MII register `reg` on the current page
    /// (`reg -= 0x10` off the standard page; `ocp_base + reg * 2`), with
    /// Linux's `int` arithmetic.
    #[inline]
    #[must_use]
    pub fn ocp_reg(&self, reg: u8) -> u32 {
        let mut r = i32::from(reg);
        if self.ocp_base != OCP_STD_PHY_BASE {
            r -= 0x10;
        }
        (i32::from(self.ocp_base) + r * 2).cast_unsigned()
    }

    /// `rtl8168g_phy_suspend_quirk()`: "Work around a hw issue with RTL8168g
    /// PHY, the quirk disables PHY MCU interrupts before PHY power-down."
    async fn rtl8168g_phy_suspend_quirk<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        value: u16,
    ) -> Result<(), Error> {
        if !crate::chip::Chip::of(self.ver).phy_suspend_quirk {
            return Ok(());
        }
        if value & mii::BMCR_RESET != 0 || value & mii::BMCR_PDOWN == 0 {
            eri_set_bits(hw, self.ver, 0x1a8, 0xfc00_0000).await
        } else {
            eri_clear_bits(hw, self.ver, 0x1a8, 0xfc00_0000).await
        }
    }

    /// `mac_mcu_write()`: `0x1f` sets `ocp_base = value << 4`; otherwise a
    /// MAC OCP write at `ocp_base + reg`.
    pub fn mac_mcu_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u16,
        value: u16,
    ) -> Result<(), Error> {
        if reg == u16::from(PHY_PAGE) {
            self.ocp_base = value << 4;
            return Ok(());
        }
        access::mac_ocp_write(hw, u32::from(self.ocp_base) + u32::from(reg), value)?;
        Ok(())
    }

    /// `mac_mcu_read()`.
    pub fn mac_mcu_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        reg: u16,
    ) -> Result<u16, Error> {
        Ok(access::mac_ocp_read(
            hw,
            u32::from(self.ocp_base) + u32::from(reg),
        )?)
    }

    // ------------------------------------------------------------------
    // phylib helpers
    // ------------------------------------------------------------------

    /// `phy_select_page()`: read the current page, switch if different;
    /// returns the old page.
    pub async fn select_page<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        page: u16,
    ) -> Result<u16, Error> {
        let old = self.read(hw, PHY_PAGE).await?;
        if old != page {
            self.write(hw, PHY_PAGE, page).await?;
        }
        Ok(old)
    }

    /// `phy_restore_page()`: back to `old` if the page changed.
    pub async fn restore_page<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        old: u16,
        page: u16,
    ) -> Result<(), Error> {
        if old != page {
            self.write(hw, PHY_PAGE, old).await?;
        }
        Ok(())
    }

    /// `phy_write_paged(page, reg, val)`.
    pub async fn write_paged<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        page: u16,
        reg: u8,
        val: u16,
    ) -> Result<(), Error> {
        let old = self.select_page(hw, page).await?;
        let r = self.write(hw, reg, val).await;
        self.restore_page(hw, old, page).await?;
        r
    }

    /// `phy_read_paged(page, reg)`.
    pub async fn read_paged<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        page: u16,
        reg: u8,
    ) -> Result<u16, Error> {
        let old = self.select_page(hw, page).await?;
        let r = self.read(hw, reg).await;
        self.restore_page(hw, old, page).await?;
        r
    }

    /// `__phy_modify()`: read, `(v & ~mask) | set`, write only if changed.
    pub async fn modify<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
        mask: u16,
        set: u16,
    ) -> Result<(), Error> {
        let v = self.read(hw, reg).await?;
        let new = (v & !mask) | set;
        if new != v {
            self.write(hw, reg, new).await?;
        }
        Ok(())
    }

    /// `phy_modify_paged(page, reg, mask, set)`.
    pub async fn modify_paged<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        page: u16,
        reg: u8,
        mask: u16,
        set: u16,
    ) -> Result<(), Error> {
        let old = self.select_page(hw, page).await?;
        let r = self.modify(hw, reg, mask, set).await;
        self.restore_page(hw, old, page).await?;
        r
    }

    /// `phy_set_bits(reg, bits)`.
    #[inline]
    pub async fn set_bits<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
        bits: u16,
    ) -> Result<(), Error> {
        self.modify(hw, reg, 0, bits).await
    }

    /// `phy_clear_bits(reg, bits)`.
    #[inline]
    pub async fn clear_bits<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        reg: u8,
        bits: u16,
    ) -> Result<(), Error> {
        self.modify(hw, reg, bits, 0).await
    }

    /// `r8168d_modify_extpage(extpage, reg, mask, val)`: on page 7, write
    /// `0x1e = extpage`, modify `reg`.
    pub async fn r8168d_modify_extpage<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        extpage: u16,
        reg: u8,
        mask: u16,
        val: u16,
    ) -> Result<(), Error> {
        let old = self.select_page(hw, 0x0007).await?;
        let r = async {
            self.write(hw, 0x1e, extpage).await?;
            self.modify(hw, reg, mask, val).await
        }
        .await;
        self.restore_page(hw, old, 0x0007).await?;
        r
    }

    /// `r8168d_phy_param(parm, mask, val)`: on page 5, write `0x05 = parm`,
    /// modify `0x06`.
    pub async fn r8168d_phy_param<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        parm: u16,
        mask: u16,
        val: u16,
    ) -> Result<(), Error> {
        let old = self.select_page(hw, 0x0005).await?;
        let r = async {
            self.write(hw, 0x05, parm).await?;
            self.modify(hw, 0x06, mask, val).await
        }
        .await;
        self.restore_page(hw, old, 0x0005).await?;
        r
    }

    /// `r8168g_phy_param(parm, mask, val)`: on page `0xa43`, write `0x13 =
    /// parm`, modify `0x14`.
    pub async fn r8168g_phy_param<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        parm: u16,
        mask: u16,
        val: u16,
    ) -> Result<(), Error> {
        let old = self.select_page(hw, 0x0a43).await?;
        let r = async {
            self.write(hw, 0x13, parm).await?;
            self.modify(hw, 0x14, mask, val).await
        }
        .await;
        self.restore_page(hw, old, 0x0a43).await?;
        r
    }

    /// `rtl8125_phy_param(parm, mask, val)`: `__phy_write_mmd(VEND2, 0xb87c,
    /// parm); __phy_modify_mmd(VEND2, 0xb87e, mask, val)`, which on these
    /// chips are GPHY OCP accesses (`r8169_mdio_write_reg_c45()`).
    pub async fn rtl8125_phy_param<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        parm: u16,
        mask: u16,
        val: u16,
    ) -> Result<(), Error> {
        phy_ocp_write(hw, 0xb87c, parm).await?;
        let v = phy_ocp_read(hw, 0xb87e).await?;
        let new = (v & !mask) | val;
        if new != v {
            phy_ocp_write(hw, 0xb87e, new).await?;
        }
        Ok(())
    }

    /// `phy_write_mmd(devad, reg, val)`: on 8168g and later the `VEND2`
    /// device is the GPHY OCP space (`r8169_mdio_write_reg_c45()`); elsewhere
    /// the Clause 22 indirect protocol through registers 13/14
    /// (`mmd_phy_indirect()`).
    pub async fn write_mmd<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        devad: u8,
        reg: u16,
        val: u16,
    ) -> Result<(), Error> {
        if self.access == PhyAccess::GphyOcp && devad == mmd::MDIO_MMD_VEND2 {
            return phy_ocp_write(hw, u32::from(reg), val).await;
        }
        self.write(hw, mii::MII_MMD_CTRL, u16::from(devad)).await?;
        self.write(hw, mii::MII_MMD_DATA, reg).await?;
        self.write(
            hw,
            mii::MII_MMD_CTRL,
            u16::from(devad) | mii::MII_MMD_CTRL_NOINCR,
        )
        .await?;
        self.write(hw, mii::MII_MMD_DATA, val).await
    }

    /// `PHYSID1 << 16 | PHYSID2`.
    pub async fn read_id<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<u32, Error> {
        let hi = self.read(hw, mii::MII_PHYSID1).await?;
        let lo = self.read(hw, mii::MII_PHYSID2).await?;
        Ok((u32::from(hi) << 16) | u32::from(lo))
    }

    /// `genphy_soft_reset()`: set `BMCR.RESET` (keeping autoneg on) and
    /// wait for it to clear.
    pub async fn soft_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        self.set_bits(
            hw,
            mii::MII_BMCR,
            mii::BMCR_RESET | mii::BMCR_ANENABLE | mii::BMCR_ANRESTART,
        )
        .await?;
        self.wait_reset_done(hw).await
    }

    /// "PHY soft reset may still be in progress": poll `BMCR.RESET` clear
    /// (`phy_read_poll_timeout(.., 50000, 600000, true)` in
    /// `r8169_apply_firmware()`).
    pub async fn wait_reset_done<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        // The look is a PHY read (awaited), so the loop is ours and `Paced`
        // keeps the clock, bound, interval and `Event::Waited`.
        let bound = hw.t.phy_reset;
        let mut w = hw::wait::Paced::start(hw.hal, Wait::PhyReset, bound);
        // sleep_before_read = true
        hw.sleep(bound.poll).await;
        loop {
            let v = self.read(hw, mii::MII_BMCR).await?;
            if v & mii::BMCR_RESET == 0 {
                w.ready(());
                return Ok(());
            }
            let last = if w.expired() {
                // read_poll_timeout(): one more look once the time is up.
                let v = self.read(hw, mii::MII_BMCR).await?;
                if v & mii::BMCR_RESET == 0 {
                    w.ready(());
                    return Ok(());
                }
                v
            } else {
                v
            };
            // Past the deadline this reports and returns the timeout.
            w.not_yet(last).await?;
        }
    }

    /// `genphy_restart_aneg()`: `BMCR |= ANENABLE | ANRESTART`, `ISOLATE` cleared.
    pub async fn restart_aneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        self.modify(
            hw,
            mii::MII_BMCR,
            mii::BMCR_ISOLATE,
            mii::BMCR_ANENABLE | mii::BMCR_ANRESTART,
        )
        .await
    }

    /// `phy_suspend()`'s effect on a Realtek PHY: `BMCR.PDOWN`.
    pub async fn power_down<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        self.set_bits(hw, mii::MII_BMCR, mii::BMCR_PDOWN).await
    }

    /// `phy_resume()`: clear `BMCR.PDOWN`.
    pub async fn power_up<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
    ) -> Result<(), Error> {
        self.clear_bits(hw, mii::MII_BMCR, mii::BMCR_PDOWN).await
    }
}

/// [`FwAccess`] over a [`Phy`] and a [`Hw`]: what `rtl_request_firmware()`
/// wires into `struct rtl_fw` (`rtl_writephy`, `rtl_readphy`,
/// `mac_mcu_write`, `mac_mcu_read`).
pub struct PhyFw<'a, 'h, H: ?Sized, M> {
    /// The PHY (and the shared `ocp_base`).
    pub phy: &'a mut Phy,
    /// The hardware context.
    pub hw: &'a Hw<'h, H, M>,
}

#[allow(clippy::unused_async_trait_impl)] // the trait is async; MAC MCU access is not
impl<H: Sleep + Diag + ?Sized, M: Mmio> FwAccess for PhyFw<'_, '_, H, M> {
    async fn phy_write(&mut self, reg: u16, val: u16) -> Result<(), Error> {
        self.phy.write(self.hw, reg as u8, val).await
    }
    async fn phy_read(&mut self, reg: u16) -> Result<u16, Error> {
        self.phy.read(self.hw, reg as u8).await
    }
    async fn mac_mcu_write(&mut self, reg: u16, val: u16) -> Result<(), Error> {
        self.phy.mac_mcu_write(self.hw, reg, val)
    }
    async fn mac_mcu_read(&mut self, reg: u16) -> Result<u16, Error> {
        self.phy.mac_mcu_read(self.hw, reg)
    }
    async fn sleep(&mut self, d: core::time::Duration) {
        self.hw.sleep(d).await;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ocp_register_mapping() {
        let mut p = Phy::new(MacVersion::V46);
        assert_eq!(p.access(), PhyAccess::GphyOcp);
        // Standard page: BMCR at 0xa400, PHYSID1 at 0xa404.
        assert_eq!(p.ocp_reg(mii::MII_BMCR), 0xa400);
        assert_eq!(p.ocp_reg(mii::MII_PHYSID1), 0xa404);
        // Page 0xa43 reg 0x13 -> 0xa436; reg 0x14 -> 0xa438.
        p.ocp_base = 0xa43 << 4;
        assert_eq!(p.ocp_reg(0x13), 0xa436);
        assert_eq!(p.ocp_reg(0x14), 0xa438);
        // Page 0xbcd reg 0x16 -> 0xbcdc; the 8125 param registers.
        p.ocp_base = 0xbcd << 4;
        assert_eq!(p.ocp_reg(0x16), 0xbcdc);
        p.ocp_base = 0xb87 << 4;
        assert_eq!(p.ocp_reg(0x16), 0xb87c);
        assert_eq!(p.ocp_reg(0x17), 0xb87e);
        p.reset_ocp_base();
        assert_eq!(p.ocp_base, OCP_STD_PHY_BASE);
        assert_eq!(Phy::new(MacVersion::V28).access(), PhyAccess::Dp2);
        assert_eq!(Phy::new(MacVersion::V06).access(), PhyAccess::Phyar);
    }
}
