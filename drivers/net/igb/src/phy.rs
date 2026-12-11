//! The PHY: `MDIC` access with the per-MAC addressing schemes (IGP paging
//! through register 31, direct 82580+ access, I210 paging through
//! register 22), identification, reset, autonegotiation, forced
//! speed/duplex, LPLU, downshift and the copper link setup per PHY type
//! (Linux `e1000_phy.c`, `e1000_82575.c` `igb_setup_copper_link_82575()`,
//! `igb_init_phy_params_82575()`, `igb_get_phy_id_82575()`).
//!
//! Every register access takes the `SW_FW_SYNC` PHY resource for this port
//! (`igb_acquire_phy_82575()`), as Linux does per access.

use eth::pause::FcMode;
use hw::{Bound, Diag, Mmio, Sleep, wait};
use intel_eth::mdic::Mdic as MdicIo;

use crate::ctx::Hw;
use crate::error::{Fault, Result, Unsupported, Vocab, Wait};
use crate::quirks::{MacType, MediaType};
use crate::regs::{
    CTRL, Ctrl, EEMNGCTL, EEMNGCTL_I210, Eemngctl, MANC, MDIC, Manc, Mdic, PHPM, Phpm,
};
use crate::sem::Semaphore;

/// MII register numbers (`PHY_*` in `e1000_defines.h`).
#[allow(missing_docs)]
pub mod reg {
    pub const CONTROL: u32 = 0x00;
    pub const STATUS: u32 = 0x01;
    pub const ID1: u32 = 0x02;
    pub const ID2: u32 = 0x03;
    pub const AUTONEG_ADV: u32 = 0x04;
    pub const LP_ABILITY: u32 = 0x05;
    pub const AUTONEG_EXP: u32 = 0x06;
    pub const CTRL_1000T: u32 = 0x09;
    pub const STATUS_1000T: u32 = 0x0A;
    pub const EXT_STATUS: u32 = 0x0F;
    /// `MAX_PHY_REG_ADDRESS`.
    pub const MAX_ADDRESS: u32 = 0x1F;
    /// `MAX_PHY_MULTI_PAGE_REG`: registers above this need a page select.
    pub const MAX_MULTI_PAGE: u32 = 0x0F;
    // M88
    pub const M88_PHY_SPEC_CTRL: u32 = 0x10;
    pub const M88_PHY_SPEC_STATUS: u32 = 0x11;
    pub const M88_EXT_PHY_SPEC_CTRL: u32 = 0x14;
    pub const M88_PHY_PAGE_SELECT: u32 = 0x1D;
    /// `I347AT4_PAGE_SELECT` (also the I210 page register).
    pub const I347AT4_PAGE_SELECT: u32 = 0x16;
    pub const E1000_M88E1112_PAGE_ADDR: u32 = 0x16;
    // IGP
    pub const IGP_PORT_CONFIG: u32 = 0x10;
    pub const IGP_PORT_STATUS: u32 = 0x11;
    pub const IGP_PORT_CTRL: u32 = 0x12;
    pub const IGP_LINK_HEALTH: u32 = 0x13;
    pub const IGP02_POWER_MGMT: u32 = 0x19;
    pub const IGP_PAGE_SELECT: u32 = 0x1F;
    // 82580
    pub const I82580_ADDR_REG: u32 = 16;
    pub const I82580_PHY_CTRL_2: u32 = 18;
    pub const I82580_CFG_REG: u32 = 22;
    pub const I82580_CTRL_REG: u32 = 23;
    pub const I82580_PHY_STATUS_2: u32 = 26;
    pub const I82580_PHY_DIAG_STATUS: u32 = 31;
}

/// MII bit values (`MII_CR_*`, `MII_SR_*`, `NWAY_*`, `CR_1000T_*`, ...).
#[allow(missing_docs)]
pub mod mii {
    pub const CR_SPEED_1000: u16 = 0x0040;
    pub const CR_FULL_DUPLEX: u16 = 0x0100;
    pub const CR_RESTART_AUTO_NEG: u16 = 0x0200;
    pub const CR_POWER_DOWN: u16 = 0x0800;
    pub const CR_AUTO_NEG_EN: u16 = 0x1000;
    pub const CR_SPEED_100: u16 = 0x2000;
    pub const CR_LOOPBACK: u16 = 0x4000;
    pub const CR_RESET: u16 = 0x8000;
    pub const SR_LINK_STATUS: u16 = 0x0004;
    pub const SR_AUTONEG_COMPLETE: u16 = 0x0020;
    pub const NWAY_AR_10T_HD_CAPS: u16 = 0x0020;
    pub const NWAY_AR_10T_FD_CAPS: u16 = 0x0040;
    pub const NWAY_AR_100TX_HD_CAPS: u16 = 0x0080;
    pub const NWAY_AR_100TX_FD_CAPS: u16 = 0x0100;
    pub const NWAY_AR_PAUSE: u16 = 0x0400;
    pub const NWAY_AR_ASM_DIR: u16 = 0x0800;
    pub const CR_1000T_HD_CAPS: u16 = 0x0100;
    pub const CR_1000T_FD_CAPS: u16 = 0x0200;
    pub const CR_1000T_MS_VALUE: u16 = 0x0800;
    pub const CR_1000T_MS_ENABLE: u16 = 0x1000;
    pub const SR_1000T_REMOTE_RX_STATUS: u16 = 0x1000;
    pub const SR_1000T_LOCAL_RX_STATUS: u16 = 0x2000;
    pub const PHY_REVISION_MASK: u32 = 0xFFFF_FFF0;
    // M88
    pub const M88_PSCR_POLARITY_REVERSAL: u16 = 0x0002;
    pub const M88_PSCR_MDI_MANUAL_MODE: u16 = 0x0000;
    pub const M88_PSCR_MDIX_MANUAL_MODE: u16 = 0x0020;
    pub const M88_PSCR_AUTO_X_1000T: u16 = 0x0040;
    pub const M88_PSCR_AUTO_X_MODE: u16 = 0x0060;
    pub const M88_PSCR_ASSERT_CRS_ON_TX: u16 = 0x0800;
    pub const M88_PSSR_REV_POLARITY: u16 = 0x0002;
    pub const M88_PSSR_DOWNSHIFT: u16 = 0x0020;
    pub const M88_PSSR_MDIX: u16 = 0x0040;
    pub const M88_PSSR_CABLE_LENGTH: u16 = 0x0380;
    pub const M88_PSSR_CABLE_LENGTH_SHIFT: u16 = 7;
    pub const M88_PSSR_SPEED: u16 = 0xC000;
    pub const M88_PSSR_1000MBS: u16 = 0x8000;
    pub const M88_EPSCR_TX_CLK_25: u16 = 0x0070;
    pub const M88_EPSCR_MASTER_DOWNSHIFT_MASK: u16 = 0x0C00;
    pub const M88_EPSCR_MASTER_DOWNSHIFT_1X: u16 = 0x0000;
    pub const M88_EPSCR_SLAVE_DOWNSHIFT_MASK: u16 = 0x0300;
    pub const M88_EPSCR_SLAVE_DOWNSHIFT_1X: u16 = 0x0100;
    pub const M88EC018_EPSCR_DOWNSHIFT_COUNTER_MASK: u16 = 0x0E00;
    pub const M88EC018_EPSCR_DOWNSHIFT_COUNTER_5X: u16 = 0x0800;
    pub const I347AT4_PSCR_DOWNSHIFT_ENABLE: u16 = 0x0800;
    pub const I347AT4_PSCR_DOWNSHIFT_MASK: u16 = 0x7000;
    pub const I347AT4_PSCR_DOWNSHIFT_6X: u16 = 0x5000;
    // IGP
    pub const IGP_PSCFR_SMART_SPEED: u16 = 0x0080;
    pub const IGP_PSCR_AUTO_MDIX: u16 = 0x1000;
    pub const IGP_PSCR_FORCE_MDI_MDIX: u16 = 0x2000;
    pub const IGP_PLHR_SS_DOWNGRADE: u16 = 0x8000;
    pub const IGP_PSSR_MDIX: u16 = 0x0800;
    pub const IGP_PSSR_POLARITY_REVERSED: u16 = 0x0002;
    pub const IGP_PSSR_SPEED_MASK: u16 = 0xC000;
    pub const IGP_PSSR_SPEED_1000MBPS: u16 = 0xC000;
    pub const IGP02_PM_D0_LPLU: u16 = 0x0002;
    pub const IGP02_PM_D3_LPLU: u16 = 0x0004;
    // 82580
    pub const I82580_CFG_ASSERT_CRS_ON_TX: u16 = 1 << 15;
    pub const I82580_CFG_ENABLE_DOWNSHIFT: u16 = 3 << 10;
    pub const I82580_PHY_CTRL2_MANUAL_MDIX: u16 = 0x0200;
    pub const I82580_PHY_CTRL2_AUTO_MDI_MDIX: u16 = 0x0400;
    pub const I82580_PHY_CTRL2_MDIX_CFG_MASK: u16 = 0x0600;
    pub const I82580_PHY_STATUS2_SPEED_MASK: u16 = 0x0300;
    pub const I82580_PHY_STATUS2_SPEED_1000MBPS: u16 = 0x0200;
    pub const I82580_PHY_STATUS2_MDIX: u16 = 0x0800;
    pub const I82580_PHY_STATUS2_REV_POLARITY: u16 = 0x0400;
    pub const I82580_DSTATUS_CABLE_LENGTH: u16 = 0x03FC;
    pub const I82580_DSTATUS_CABLE_LENGTH_SHIFT: u16 = 2;
}

/// `ADVERTISE_*` bits of `phy->autoneg_advertised` / `mac->forced_speed_duplex`.
#[allow(missing_docs)]
pub mod adv {
    pub const ADVERTISE_10_HALF: u16 = 0x0001;
    pub const ADVERTISE_10_FULL: u16 = 0x0002;
    pub const ADVERTISE_100_HALF: u16 = 0x0004;
    pub const ADVERTISE_100_FULL: u16 = 0x0008;
    pub const ADVERTISE_1000_HALF: u16 = 0x0010;
    pub const ADVERTISE_1000_FULL: u16 = 0x0020;
    /// `E1000_ALL_SPEED_DUPLEX`.
    pub const ALL_SPEED_DUPLEX: u16 = ADVERTISE_10_HALF
        | ADVERTISE_10_FULL
        | ADVERTISE_100_HALF
        | ADVERTISE_100_FULL
        | ADVERTISE_1000_FULL;
    /// `E1000_ALL_NOT_GIG`.
    pub const ALL_NOT_GIG: u16 =
        ADVERTISE_10_HALF | ADVERTISE_10_FULL | ADVERTISE_100_HALF | ADVERTISE_100_FULL;
    /// `E1000_ALL_100_SPEED`.
    pub const ALL_100_SPEED: u16 = ADVERTISE_100_HALF | ADVERTISE_100_FULL;
    /// `E1000_ALL_10_SPEED`.
    pub const ALL_10_SPEED: u16 = ADVERTISE_10_HALF | ADVERTISE_10_FULL;
    /// `E1000_ALL_HALF_DUPLEX`.
    pub const ALL_HALF_DUPLEX: u16 = ADVERTISE_10_HALF | ADVERTISE_100_HALF;
    /// `AUTONEG_ADVERTISE_SPEED_DEFAULT`.
    pub const DEFAULT: u16 = ALL_SPEED_DUPLEX;
}

/// PHY ids (`*_PHY_ID`).
#[allow(missing_docs)]
pub mod id {
    pub const M88E1111_I: u32 = 0x0141_0CC0;
    pub const M88E1112_E: u32 = 0x0141_0C90;
    pub const I347AT4_E: u32 = 0x0141_0DC0;
    pub const M88E1512_E: u32 = 0x0141_0DD0;
    pub const M88E1543_E: u32 = 0x0141_0EA0;
    pub const IGP03E1000_E: u32 = 0x02A8_0390;
    pub const I82580_I: u32 = 0x0154_03A0;
    pub const I350_I: u32 = 0x0154_03B0;
    pub const I210_I: u32 = 0x0141_0C00;
    pub const BCM54616_E: u32 = 0x0362_5D10;
    /// `M88_VENDOR`: `PHY_ID1` of any Marvell part.
    pub const M88_VENDOR: u16 = 0x0141;
}

/// `enum e1000_phy_type`, the members igb drives.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyKind {
    /// Not identified yet.
    Unknown,
    /// No PHY (serdes).
    None,
    /// Marvell 88E1111/1112/1340/1512/1543 (`e1000_phy_m88`).
    M88,
    /// Intel IGP3 (82575/82576 internal, `e1000_phy_igp_3`).
    Igp3,
    /// 82580/I350 internal (`e1000_phy_82580`).
    I82580,
    /// I210/I211 internal (`e1000_phy_i210`).
    I210,
    /// Broadcom 54616 (`e1000_phy_bcm54616`), left alone.
    Bcm54616,
}

/// `igb_init_phy_params_82575()`'s id switch.
#[must_use]
pub const fn phy_kind_from_id(id: u32) -> PhyKind {
    match id {
        id::M88E1543_E | id::M88E1512_E | id::I347AT4_E | id::M88E1112_E | id::M88E1111_I => {
            PhyKind::M88
        }
        id::IGP03E1000_E => PhyKind::Igp3,
        id::I82580_I | id::I350_I => PhyKind::I82580,
        id::I210_I => PhyKind::I210,
        id::BCM54616_E => PhyKind::Bcm54616,
        _ => PhyKind::Unknown,
    }
}

/// MDI/MDI-X selection (`phy->mdix`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Mdix {
    /// Automatic.
    #[default]
    Auto,
    /// Force MDI.
    Mdi,
    /// Force MDI-X.
    Mdix,
    /// Auto for 1000BASE-T only (M88).
    Auto1000Only,
}

/// `enum e1000_smart_speed`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SmartSpeed {
    /// Leave the PHY's setting.
    #[default]
    Default,
    /// Enable.
    On,
    /// Disable.
    Off,
}

/// `enum e1000_ms_type`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum MsType {
    /// Hardware default / unchanged.
    #[default]
    HwDefault,
    /// Force master.
    ForceMaster,
    /// Force slave.
    ForceSlave,
    /// Auto.
    Auto,
}

/// How `MDIC` reaches the PHY's registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Access {
    /// 82575/82576: `igb_read_phy_reg_igp()`, page select through
    /// register 31 for offsets above 15.
    Igp,
    /// 82580/I350/I354/I210/I211: `igb_read_phy_reg_82580()`, the offset
    /// is written as given (callers select pages through register 22).
    Direct,
}

/// Owned PHY state (`struct e1000_phy_info`, the parts that are state).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    /// MDIO address (`phy->addr`, 1 for the integrated PHYs).
    pub addr: u8,
    /// `PHY_ID1 << 16 | (PHY_ID2 & PHY_REVISION_MASK)`.
    pub id: u32,
    /// `PHY_ID2 & ~PHY_REVISION_MASK`.
    pub revision: u32,
    /// What it is.
    pub kind: PhyKind,
    /// The medium.
    pub media: MediaType,
    /// The MAC this PHY hangs off.
    pub mac: MacType,
    /// `SW_FW_SYNC` mask for this port's PHY.
    pub swfw_mask: u16,
    /// `phy->autoneg_mask`.
    pub autoneg_mask: u16,
    /// `phy->autoneg_advertised` (0 = everything in the mask).
    pub autoneg_advertised: u16,
    /// `phy->mdix`.
    pub mdix: Mdix,
    /// `phy->smart_speed`.
    pub smart_speed: SmartSpeed,
    /// `phy->ms_type`.
    pub ms_type: MsType,
    /// `phy->original_ms_type`, read back from the PHY.
    pub original_ms_type: MsType,
    /// `phy->reset_disable`.
    pub reset_disable: bool,
    /// `phy->autoneg_wait_to_complete`.
    pub autoneg_wait_to_complete: bool,
    /// `phy->disable_polarity_correction`.
    pub disable_polarity_correction: bool,
    /// `phy->speed_downgraded` (`igb_check_downshift()`).
    pub speed_downgraded: bool,
    /// `hw->bus.func`.
    pub func: u8,
    /// The `MDIC` transaction (`MDIC.READY` bound).
    pub mdic: MdicIo<Vocab>,
}

impl Phy {
    /// Fresh state before identification (`igb_init_phy_params_82575()`
    /// defaults: address 1, `AUTONEG_ADVERTISE_SPEED_DEFAULT`).
    #[must_use]
    pub const fn new(
        mac: MacType,
        media: MediaType,
        swfw_mask: u16,
        func: u8,
        mdic_ready: Bound,
    ) -> Self {
        Self {
            addr: 1,
            id: 0,
            revision: 0,
            kind: if matches!(media, MediaType::Copper) {
                PhyKind::Unknown
            } else {
                PhyKind::None
            },
            media,
            mac,
            swfw_mask,
            autoneg_mask: adv::DEFAULT,
            autoneg_advertised: 0,
            mdix: Mdix::Auto,
            smart_speed: SmartSpeed::Default,
            ms_type: MsType::HwDefault,
            original_ms_type: MsType::HwDefault,
            reset_disable: false,
            autoneg_wait_to_complete: false,
            disable_polarity_correction: false,
            speed_downgraded: false,
            func,
            mdic: MdicIo::new(1, mdic_ready),
        }
    }

    /// The register access scheme for this MAC.
    #[must_use]
    pub const fn access(&self) -> Access {
        match self.mac {
            MacType::I82575 | MacType::I82576 => Access::Igp,
            _ => Access::Direct,
        }
    }

    // --- MDIC ---

    /// `igb_read_phy_reg_mdic()`: one MDI read of `offset` (0..=31) at
    /// `addr`, polling `READY`.
    pub async fn mdic_read<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u32,
    ) -> Result<u16> {
        self.mdic.at(self.addr).read(hw.hal, hw.regs, offset).await
    }

    /// `igb_write_phy_reg_mdic()`.
    pub async fn mdic_write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u32,
        data: u16,
    ) -> Result<()> {
        self.mdic
            .at(self.addr)
            .write(hw.hal, hw.regs, offset, data)
            .await
    }

    /// `phy.ops.read_reg`: acquire the PHY resource, select the page if
    /// the scheme needs it, read, release.
    pub async fn read_reg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
    ) -> Result<u16> {
        sem.acquire_swfw_sync(hw.hal, hw.regs, self.swfw_mask)
            .await?;
        let r = self.read_reg_locked(hw, offset).await;
        sem.release_swfw_sync(hw.hal, hw.regs, self.swfw_mask).await;
        r
    }

    /// `phy.ops.write_reg`.
    pub async fn write_reg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
        data: u16,
    ) -> Result<()> {
        sem.acquire_swfw_sync(hw.hal, hw.regs, self.swfw_mask)
            .await?;
        let r = self.write_reg_locked(hw, offset, data).await;
        sem.release_swfw_sync(hw.hal, hw.regs, self.swfw_mask).await;
        r
    }

    /// The read without the semaphore (`igb_read_phy_reg_igp()`'s body /
    /// `igb_read_phy_reg_82580()`'s body).
    pub async fn read_reg_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u32,
    ) -> Result<u16> {
        match self.access() {
            Access::Igp => {
                if offset > reg::MAX_MULTI_PAGE {
                    self.mdic_write(hw, reg::IGP_PAGE_SELECT, offset as u16)
                        .await?;
                }
                self.mdic_read(hw, offset & reg::MAX_ADDRESS).await
            }
            Access::Direct => self.mdic_read(hw, offset).await,
        }
    }

    /// The write without the semaphore.
    pub async fn write_reg_locked<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        offset: u32,
        data: u16,
    ) -> Result<()> {
        match self.access() {
            Access::Igp => {
                if offset > reg::MAX_MULTI_PAGE {
                    self.mdic_write(hw, reg::IGP_PAGE_SELECT, offset as u16)
                        .await?;
                }
                self.mdic_write(hw, offset & reg::MAX_ADDRESS, data).await
            }
            Access::Direct => self.mdic_write(hw, offset, data).await,
        }
    }

    /// Read-modify-write of one register under one semaphore hold.
    pub async fn modify_reg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        offset: u32,
        f: impl FnOnce(u16) -> u16,
    ) -> Result<u16> {
        sem.acquire_swfw_sync(hw.hal, hw.regs, self.swfw_mask)
            .await?;
        let r = async {
            let v = f(self.read_reg_locked(hw, offset).await?);
            self.write_reg_locked(hw, offset, v).await?;
            Ok(v)
        }
        .await;
        sem.release_swfw_sync(hw.hal, hw.regs, self.swfw_mask).await;
        r
    }

    // --- identification and reset ---

    /// `igb_get_phy_id()` (via `igb_get_phy_id_82575()` for the
    /// integrated PHY at address 1): read `PHY_ID1`/`PHY_ID2`, classify.
    /// SGMII PHYs behind I2C are not probed ([`Unsupported::I2cPhy`]).
    pub async fn get_phy_id<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        sgmii_active: bool,
    ) -> Result<()> {
        if sgmii_active {
            // igb_sgmii_uses_mdio_82575: MDIC.DEST / MDICNFG.EXT_MDIO give the
            // address; the I2C scan is out of scope.
            let ext_mdio = match self.access() {
                Access::Igp => hw.read(MDIC).is_set(Mdic::DEST),
                Access::Direct => hw
                    .read(crate::regs::MDICNFG)
                    .is_set(crate::regs::Mdicnfg::EXT_MDIO),
            };
            if !ext_mdio {
                return Err(Unsupported::I2cPhy.into());
            }
            self.addr = match self.access() {
                Access::Igp => hw.read(MDIC).get(Mdic::PHY) as u8,
                Access::Direct => {
                    hw.read(crate::regs::MDICNFG).get(crate::regs::Mdicnfg::PHY) as u8
                }
            };
        } else {
            self.addr = 1;
        }
        // "ensure PHY page selection to fix misconfigured i210"
        if matches!(self.mac, MacType::I210 | MacType::I211) {
            self.write_reg(hw, sem, reg::I347AT4_PAGE_SELECT, 0).await?;
        }
        let id1 = self.read_reg(hw, sem, reg::ID1).await?;
        hw.sleep(hw.t.phy_id_gap).await;
        let id2 = self.read_reg(hw, sem, reg::ID2).await?;
        self.id = (u32::from(id1) << 16) | (u32::from(id2) & mii::PHY_REVISION_MASK);
        self.revision = u32::from(id2) & !mii::PHY_REVISION_MASK;
        self.kind = phy_kind_from_id(self.id);
        if self.kind == PhyKind::Unknown {
            return Err(Fault::UnknownPhy { id: self.id }.into());
        }
        Ok(())
    }

    /// `igb_check_reset_block()`: `MANC.BLK_PHY_RST_ON_IDE`.
    #[must_use]
    pub fn reset_blocked<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> bool {
        hw.read(MANC).is_set(Manc::BLK_PHY_RST_ON_IDE)
    }

    /// `igb_phy_hw_reset()`: unless blocked, pulse `CTRL.PHY_RST` under
    /// the PHY semaphore, then `get_cfg_done` (`igb_get_cfg_done_82575()`
    /// / `_i210()`), then the IGP3 init script when the EEPROM is absent.
    pub async fn hw_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        if Self::reset_blocked(hw) {
            return Ok(());
        }
        sem.acquire_swfw_sync(hw.hal, hw.regs, self.swfw_mask)
            .await?;
        let ctrl = hw.read(CTRL);
        hw.write(CTRL, ctrl.with(Ctrl::PHY_RST, 1));
        hw.flush();
        hw.sleep(hw.t.phy_reset_assert).await;
        hw.write(CTRL, ctrl);
        hw.flush();
        hw.sleep(hw.t.phy_reset_settle).await;
        sem.release_swfw_sync(hw.hal, hw.regs, self.swfw_mask).await;
        self.get_cfg_done(hw, sem).await
    }

    /// `igb_get_cfg_done_82575()` / `igb_get_cfg_done_i210()`: wait for
    /// this port's `EEMNGCTL` done bit (a timeout is only logged: "MNG
    /// configuration cycle has not completed"), then if the EEPROM is not
    /// marked present and the PHY is IGP3, run the init script.
    pub async fn get_cfg_done<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        let (r, bit) = if matches!(self.mac, MacType::I210 | MacType::I211) {
            (EEMNGCTL_I210, Eemngctl::CFG_DONE_PORT_0)
        } else {
            (
                EEMNGCTL,
                match self.func {
                    1 => Eemngctl::CFG_DONE_PORT_1,
                    2 => Eemngctl::CFG_DONE_PORT_2,
                    3 => Eemngctl::CFG_DONE_PORT_3,
                    _ => Eemngctl::CFG_DONE_PORT_0,
                },
            )
        };
        // A plain timeout is only logged by Linux ("MNG configuration cycle
        // has not completed"); a vanished device is not.
        if let Err(w @ wait::Waited::Gone { .. }) = wait::bit(
            hw.hal,
            Wait::PhyCfgDone,
            hw.regs,
            r,
            bit,
            true,
            hw.t.phy_cfg_done,
        )
        .await
        {
            return Err(w.into());
        }
        if !crate::nvm::Nvm::present(hw) && self.kind == PhyKind::Igp3 {
            self.init_script_igp3(hw, sem).await?;
        }
        Ok(())
    }

    /// `igb_phy_sw_reset()`: `BMCR.RESET`, then 1 µs.
    pub async fn sw_reset<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        self.modify_reg(hw, sem, reg::CONTROL, |c| c | mii::CR_RESET)
            .await?;
        hw.sleep(hw.t.phy_sw_reset_settle).await;
        Ok(())
    }

    /// `igb_phy_init_script_igp3()`: the register script for an IGP3 with
    /// no EEPROM.
    pub async fn init_script_igp3<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        for &(r, v) in IGP3_INIT_SCRIPT {
            self.write_reg(hw, sem, r, v).await?;
        }
        Ok(())
    }

    // --- link ---

    /// `igb_phy_has_link()`: read `PHY_STATUS` twice ("the link bit being
    /// sticky") up to `iterations` times, `interval` apart.
    pub async fn has_link<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        iterations: u32,
        interval: core::time::Duration,
    ) -> Result<bool> {
        for i in 0..iterations {
            let first = self.read_reg(hw, sem, reg::STATUS).await;
            if first.is_err() && !interval.is_zero() {
                // "another entity may have ownership of the resources, wait
                // and try again"
                hw.sleep(interval).await;
            }
            let status = self.read_reg(hw, sem, reg::STATUS).await?;
            if status & mii::SR_LINK_STATUS != 0 {
                return Ok(true);
            }
            if i + 1 < iterations && !interval.is_zero() {
                hw.sleep(interval).await;
            }
        }
        Ok(false)
    }

    /// `igb_wait_autoneg()`: up to `PHY_AUTO_NEG_LIMIT` × 100 ms for
    /// `AUTONEG_COMPLETE` (expiry is not an error).
    pub async fn wait_autoneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<bool> {
        let t = hw.t;
        let attempts = attempts(t.autoneg_complete);
        let mut i = 0u32;
        loop {
            let _ = self.read_reg(hw, sem, reg::STATUS).await?;
            let s = self.read_reg(hw, sem, reg::STATUS).await?;
            if s & mii::SR_AUTONEG_COMPLETE != 0 {
                return Ok(true);
            }
            i += 1;
            if i >= attempts {
                return Ok(false);
            }
            hw.sleep(t.autoneg_complete.poll).await;
        }
    }

    /// `igb_phy_setup_autoneg()`: program registers 4 and 9 from
    /// `autoneg_advertised` and `fc`.
    pub async fn setup_autoneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        fc: FcMode,
    ) -> Result<()> {
        self.autoneg_advertised &= self.autoneg_mask;
        let adv_reg = self.read_reg(hw, sem, reg::AUTONEG_ADV).await?;
        let gig = self.autoneg_mask & adv::ADVERTISE_1000_FULL != 0;
        let ctrl1000 = if gig {
            self.read_reg(hw, sem, reg::CTRL_1000T).await?
        } else {
            0
        };
        let (adv_reg, ctrl1000) = autoneg_regs(adv_reg, ctrl1000, self.autoneg_advertised, fc);
        self.write_reg(hw, sem, reg::AUTONEG_ADV, adv_reg).await?;
        if gig {
            self.write_reg(hw, sem, reg::CTRL_1000T, ctrl1000).await?;
        }
        Ok(())
    }

    /// `igb_copper_link_autoneg()`: advertise, restart autoneg, optionally
    /// wait. Returns whether autoneg completed when waiting.
    pub async fn copper_link_autoneg<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        fc: FcMode,
    ) -> Result<()> {
        self.autoneg_advertised &= self.autoneg_mask;
        if self.autoneg_advertised == 0 {
            self.autoneg_advertised = self.autoneg_mask;
        }
        self.setup_autoneg(hw, sem, fc).await?;
        self.modify_reg(hw, sem, reg::CONTROL, |c| {
            c | mii::CR_AUTO_NEG_EN | mii::CR_RESTART_AUTO_NEG
        })
        .await?;
        if self.autoneg_wait_to_complete {
            let _ = self.wait_autoneg(hw, sem).await?;
        }
        Ok(())
    }

    /// `igb_copper_link_setup_igp()`.
    pub async fn setup_igp<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        autoneg: bool,
    ) -> Result<()> {
        if self.reset_disable {
            return Ok(());
        }
        self.hw_reset(hw, sem).await?;
        // "Wait 100ms for MAC to configure PHY from NVM settings, to avoid
        // timeout issues when LFS is enabled."
        hw.sleep(hw.t.after_igp_phy_reset).await;
        self.set_d0_lplu(hw, sem, false).await?;
        let mdix = self.mdix;
        self.modify_reg(hw, sem, reg::IGP_PORT_CTRL, |d| igp_port_ctrl_mdix(d, mdix))
            .await?;
        if autoneg {
            if self.autoneg_advertised == adv::ADVERTISE_1000_FULL {
                self.modify_reg(hw, sem, reg::IGP_PORT_CONFIG, |d| {
                    d & !mii::IGP_PSCFR_SMART_SPEED
                })
                .await?;
                self.modify_reg(hw, sem, reg::CTRL_1000T, |d| d & !mii::CR_1000T_MS_ENABLE)
                    .await?;
            }
            self.set_master_slave_mode(hw, sem).await?;
        }
        Ok(())
    }

    /// `igb_set_master_slave_mode()` (also the tail of
    /// `igb_copper_link_setup_igp()`): record the PHY's master/slave
    /// setting and apply `ms_type`.
    pub async fn set_master_slave_mode<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        let data = self.read_reg(hw, sem, reg::CTRL_1000T).await?;
        self.original_ms_type = ms_type_from_ctrl1000(data);
        let new = ctrl1000_with_ms_type(data, self.ms_type);
        self.write_reg(hw, sem, reg::CTRL_1000T, new).await
    }

    /// `igb_copper_link_setup_m88()`.
    pub async fn setup_m88<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        if self.reset_disable {
            return Ok(());
        }
        let (mdix, dpc) = (self.mdix, self.disable_polarity_correction);
        self.modify_reg(hw, sem, reg::M88_PHY_SPEC_CTRL, |d| {
            m88_pscr(d, mdix, dpc, false) | mii::M88_PSCR_ASSERT_CRS_ON_TX
        })
        .await?;
        if self.revision < 4 {
            let (rev, id) = (self.revision, self.id);
            self.modify_reg(hw, sem, reg::M88_EXT_PHY_SPEC_CTRL, |d| {
                m88_epscr(d, rev, id)
            })
            .await?;
        }
        self.sw_reset(hw, sem).await
    }

    /// `igb_copper_link_setup_m88_gen2()` (I347AT4, M88E1112, M88E1543,
    /// M88E1512, I210).
    pub async fn setup_m88_gen2<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        if self.reset_disable {
            return Ok(());
        }
        let (mdix, dpc, id) = (self.mdix, self.disable_polarity_correction, self.id);
        let mut pscr = m88_pscr(
            self.read_reg(hw, sem, reg::M88_PHY_SPEC_CTRL).await?,
            mdix,
            dpc,
            id == id::M88E1112_E,
        );
        if id == id::M88E1543_E {
            pscr &= !mii::I347AT4_PSCR_DOWNSHIFT_ENABLE;
            self.write_reg(hw, sem, reg::M88_PHY_SPEC_CTRL, pscr)
                .await?;
            self.sw_reset(hw, sem).await?;
        }
        pscr &= !mii::I347AT4_PSCR_DOWNSHIFT_MASK;
        pscr |= mii::I347AT4_PSCR_DOWNSHIFT_6X | mii::I347AT4_PSCR_DOWNSHIFT_ENABLE;
        self.write_reg(hw, sem, reg::M88_PHY_SPEC_CTRL, pscr)
            .await?;
        self.sw_reset(hw, sem).await?;
        self.set_master_slave_mode(hw, sem).await
    }

    /// `igb_copper_link_setup_82580()`.
    pub async fn setup_82580<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        if self.reset_disable {
            return Ok(());
        }
        if self.kind == PhyKind::I82580 {
            self.hw_reset(hw, sem).await?;
        }
        self.modify_reg(hw, sem, reg::I82580_CFG_REG, |d| {
            d | mii::I82580_CFG_ASSERT_CRS_ON_TX | mii::I82580_CFG_ENABLE_DOWNSHIFT
        })
        .await?;
        let mdix = self.mdix;
        self.modify_reg(hw, sem, reg::I82580_PHY_CTRL_2, |d| {
            i82580_ctrl2_mdix(d, mdix)
        })
        .await?;
        Ok(())
    }

    /// `igb_phy_force_speed_duplex_setup()` + the per-PHY force routines
    /// (`_m88`, `_igp`, `_82580`): force `CTRL` and `BMCR`, wait for link
    /// (`PHY_FORCE_LIMIT` × 100 ms, twice) when `autoneg_wait_to_complete`.
    /// Flow control is turned off by the caller (`fc.current_mode = None`).
    pub async fn force_speed_duplex<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        forced: u16,
    ) -> Result<()> {
        let is_m88 = matches!(self.kind, PhyKind::M88 | PhyKind::I210);
        if self.kind == PhyKind::M88 {
            // "M88E1000 requires MDI forced whenever speed and duplex are forced."
            self.modify_reg(hw, sem, reg::M88_PHY_SPEC_CTRL, |d| {
                d & !mii::M88_PSCR_AUTO_X_MODE
            })
            .await?;
        }
        let bmcr = self.read_reg(hw, sem, reg::CONTROL).await?;
        let (ctrl, bmcr) = force_speed_duplex_regs(hw.read(CTRL), bmcr, forced);
        crate::mac::Mac::config_collision_dist(hw);
        hw.write(CTRL, ctrl);
        self.write_reg(hw, sem, reg::CONTROL, bmcr).await?;
        match self.kind {
            PhyKind::Igp3 => {
                self.modify_reg(hw, sem, reg::IGP_PORT_CTRL, |d| {
                    d & !(mii::IGP_PSCR_AUTO_MDIX | mii::IGP_PSCR_FORCE_MDI_MDIX)
                })
                .await?;
                hw.sleep(hw.t.phy_sw_reset_settle).await;
            }
            PhyKind::M88 | PhyKind::I210 => self.sw_reset(hw, sem).await?,
            _ => {}
        }
        if self.autoneg_wait_to_complete {
            let t = hw.t;
            let n = attempts(t.phy_force_link);
            // igb_phy_force_speed_duplex_igp(): 10 ms between looks; M88: 100 ms.
            let interval = if self.kind == PhyKind::Igp3 {
                t.phy_force_poll_igp
            } else {
                t.phy_force_link.poll
            };
            if !self.has_link(hw, sem, n, interval).await?
                && is_m88
                && self.kind == PhyKind::M88
                && !matches!(
                    self.id,
                    id::I347AT4_E | id::M88E1112_E | id::M88E1543_E | id::M88E1512_E
                )
            {
                // "We didn't get link. Reset the DSP and cross our fingers."
                self.write_reg(hw, sem, reg::M88_PHY_PAGE_SELECT, 0x001d)
                    .await?;
                self.write_reg(hw, sem, 0x1e, 0x00c1).await?; // igb_phy_reset_dsp: GEN_CONTROL
                self.write_reg(hw, sem, 0x1e, 0x0000).await?;
            }
            let _ = self.has_link(hw, sem, n, interval).await?;
        }
        if self.kind == PhyKind::M88
            && !matches!(
                self.id,
                id::I347AT4_E | id::M88E1112_E | id::M88E1543_E | id::M88E1512_E
            )
        {
            // Re-force TX_CLK to 25 MHz and re-enable CRS on Tx after the reset.
            self.modify_reg(hw, sem, reg::M88_EXT_PHY_SPEC_CTRL, |d| {
                d | mii::M88_EPSCR_TX_CLK_25
            })
            .await?;
            self.modify_reg(hw, sem, reg::M88_PHY_SPEC_CTRL, |d| {
                d | mii::M88_PSCR_ASSERT_CRS_ON_TX
            })
            .await?;
        }
        Ok(())
    }

    /// `igb_set_d0_lplu_state_82575()` (IGP3, through PHY register 0x19
    /// and `PORT_CONFIG`) / `igb_set_d0_lplu_state_82580()` (through
    /// `PHPM` in BAR0).
    pub async fn set_d0_lplu<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        active: bool,
    ) -> Result<()> {
        match self.kind {
            PhyKind::Igp3 => {
                self.modify_reg(hw, sem, reg::IGP02_POWER_MGMT, |d| {
                    if active {
                        d | mii::IGP02_PM_D0_LPLU
                    } else {
                        d & !mii::IGP02_PM_D0_LPLU
                    }
                })
                .await?;
                let ss = self.smart_speed;
                let f = move |d: u16| -> Option<u16> {
                    if active {
                        Some(d & !mii::IGP_PSCFR_SMART_SPEED)
                    } else {
                        match ss {
                            SmartSpeed::On => Some(d | mii::IGP_PSCFR_SMART_SPEED),
                            SmartSpeed::Off => Some(d & !mii::IGP_PSCFR_SMART_SPEED),
                            SmartSpeed::Default => None,
                        }
                    }
                };
                if f(0).is_some() {
                    self.modify_reg(hw, sem, reg::IGP_PORT_CONFIG, |d| f(d).unwrap_or(d))
                        .await?;
                }
                Ok(())
            }
            PhyKind::I82580 | PhyKind::I210 => {
                let ss = self.smart_speed;
                hw.modify(PHPM, |p| phpm_d0_lplu(p, active, ss));
                Ok(())
            }
            _ => Ok(()),
        }
    }

    /// `igb_check_downshift()`: record whether SmartSpeed downgraded the link.
    pub async fn check_downshift<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        let (offset, mask) = match self.kind {
            PhyKind::M88 | PhyKind::I210 => (reg::M88_PHY_SPEC_STATUS, mii::M88_PSSR_DOWNSHIFT),
            PhyKind::Igp3 => (reg::IGP_LINK_HEALTH, mii::IGP_PLHR_SS_DOWNGRADE),
            _ => {
                self.speed_downgraded = false;
                return Ok(());
            }
        };
        let d = self.read_reg(hw, sem, offset).await?;
        self.speed_downgraded = d & mask != 0;
        Ok(())
    }

    /// `igb_power_up_phy_copper()`: clear `BMCR.PDOWN`.
    pub async fn power_up<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        self.modify_reg(hw, sem, reg::CONTROL, |c| c & !mii::CR_POWER_DOWN)
            .await?;
        Ok(())
    }

    /// `igb_power_down_phy_copper()`: set `BMCR.PDOWN`, wait 1 ms.
    pub async fn power_down<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
    ) -> Result<()> {
        self.modify_reg(hw, sem, reg::CONTROL, |c| c | mii::CR_POWER_DOWN)
            .await?;
        hw.sleep(hw.t.power_down_settle).await;
        Ok(())
    }

    /// `igb_read_phy_reg()` for pages on the I210 (`I347AT4_PAGE_SELECT`)
    /// and 82580 family: select `page`, read `offset`.
    pub async fn read_paged<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &mut Semaphore,
        page: u16,
        offset: u32,
    ) -> Result<u16> {
        self.write_reg(hw, sem, reg::I347AT4_PAGE_SELECT, page)
            .await?;
        let r = self.read_reg(hw, sem, offset).await;
        // Restoring page 0 is best effort; the read's result is what counts.
        let restore = self.write_reg(hw, sem, reg::I347AT4_PAGE_SELECT, 0).await;
        hw::ignore(hw.hal, Wait::MdicReady, restore);
        r
    }
}

/// `igb_phy_setup_autoneg()`'s register arithmetic: registers 4 and 9
/// rewritten for `advertised` and `fc`. The pause bits are
/// [`intel_eth::fc::advertisement`].
#[inline]
#[must_use]
pub const fn autoneg_regs(adv_reg: u16, ctrl1000: u16, advertised: u16, fc: FcMode) -> (u16, u16) {
    let mut a = adv_reg
        & !(mii::NWAY_AR_100TX_FD_CAPS
            | mii::NWAY_AR_100TX_HD_CAPS
            | mii::NWAY_AR_10T_FD_CAPS
            | mii::NWAY_AR_10T_HD_CAPS);
    let mut g = ctrl1000 & !(mii::CR_1000T_HD_CAPS | mii::CR_1000T_FD_CAPS);
    if advertised & adv::ADVERTISE_10_HALF != 0 {
        a |= mii::NWAY_AR_10T_HD_CAPS;
    }
    if advertised & adv::ADVERTISE_10_FULL != 0 {
        a |= mii::NWAY_AR_10T_FD_CAPS;
    }
    if advertised & adv::ADVERTISE_100_HALF != 0 {
        a |= mii::NWAY_AR_100TX_HD_CAPS;
    }
    if advertised & adv::ADVERTISE_100_FULL != 0 {
        a |= mii::NWAY_AR_100TX_FD_CAPS;
    }
    // "We do not allow the Phy to advertise 1000 Mb Half Duplex"
    if advertised & adv::ADVERTISE_1000_FULL != 0 {
        g |= mii::CR_1000T_FD_CAPS;
    }
    a = (a & !(mii::NWAY_AR_ASM_DIR | mii::NWAY_AR_PAUSE)) | intel_eth::fc::advertisement(fc);
    (a, g)
}

/// `igb_phy_force_speed_duplex_setup()`: `(CTRL, BMCR)` for a forced
/// speed/duplex (`E1000_ALL_*` bit in `forced`).
#[inline]
#[must_use]
pub const fn force_speed_duplex_regs(ctrl: Ctrl, bmcr: u16, forced: u16) -> (Ctrl, u16) {
    let mut c = ctrl
        .with(Ctrl::FRCSPD, 1)
        .with(Ctrl::FRCDPX, 1)
        .with(Ctrl::SPD_SEL, 0)
        .without(Ctrl::ASDE);
    let mut b = bmcr & !mii::CR_AUTO_NEG_EN;
    if forced & adv::ALL_HALF_DUPLEX != 0 {
        c = c.without(Ctrl::FD);
        b &= !mii::CR_FULL_DUPLEX;
    } else {
        c = c.with(Ctrl::FD, 1);
        b |= mii::CR_FULL_DUPLEX;
    }
    if forced & adv::ALL_100_SPEED != 0 {
        c = c.with(Ctrl::SPD_SEL, Ctrl::SPD_100);
        b |= mii::CR_SPEED_100;
        b &= !mii::CR_SPEED_1000;
    } else {
        c = c.with(Ctrl::SPD_SEL, Ctrl::SPD_10);
        b &= !(mii::CR_SPEED_1000 | mii::CR_SPEED_100);
    }
    (c, b)
}

/// IGP `PORT_CTRL` MDI/MDI-X bits for `mdix`.
#[inline]
#[must_use]
pub const fn igp_port_ctrl_mdix(d: u16, mdix: Mdix) -> u16 {
    let d = d & !mii::IGP_PSCR_AUTO_MDIX;
    match mdix {
        Mdix::Mdi => d & !mii::IGP_PSCR_FORCE_MDI_MDIX,
        Mdix::Mdix => d | mii::IGP_PSCR_FORCE_MDI_MDIX,
        Mdix::Auto | Mdix::Auto1000Only => d | mii::IGP_PSCR_AUTO_MDIX,
    }
}

/// M88 `PHY_SPEC_CTRL` crossover and polarity bits
/// (`igb_copper_link_setup_m88[_gen2]()`); `m88e1112` lacks the
/// 1000-only mode.
#[inline]
#[must_use]
pub const fn m88_pscr(
    d: u16,
    mdix: Mdix,
    disable_polarity_correction: bool,
    m88e1112: bool,
) -> u16 {
    let mut d = d & !mii::M88_PSCR_AUTO_X_MODE;
    d |= match mdix {
        Mdix::Mdi => mii::M88_PSCR_MDI_MANUAL_MODE,
        Mdix::Mdix => mii::M88_PSCR_MDIX_MANUAL_MODE,
        Mdix::Auto1000Only if !m88e1112 => mii::M88_PSCR_AUTO_X_1000T,
        _ => mii::M88_PSCR_AUTO_X_MODE,
    };
    d &= !mii::M88_PSCR_POLARITY_REVERSAL;
    if disable_polarity_correction {
        d |= mii::M88_PSCR_POLARITY_REVERSAL;
    }
    d
}

/// M88 `EXT_PHY_SPEC_CTRL` for revisions below 4: 25 MHz TX_CLK and the
/// downshift counters (5x on an M88E1111 rev 2, 1x otherwise).
#[inline]
#[must_use]
pub const fn m88_epscr(d: u16, revision: u32, phy_id: u32) -> u16 {
    let mut d = d | mii::M88_EPSCR_TX_CLK_25;
    if revision == 2 && phy_id == id::M88E1111_I {
        d &= !mii::M88EC018_EPSCR_DOWNSHIFT_COUNTER_MASK;
        d |= mii::M88EC018_EPSCR_DOWNSHIFT_COUNTER_5X;
    } else {
        d &= !(mii::M88_EPSCR_MASTER_DOWNSHIFT_MASK | mii::M88_EPSCR_SLAVE_DOWNSHIFT_MASK);
        d |= mii::M88_EPSCR_MASTER_DOWNSHIFT_1X | mii::M88_EPSCR_SLAVE_DOWNSHIFT_1X;
    }
    d
}

/// 82580 `PHY_CTRL_2` MDI/MDI-X bits.
#[inline]
#[must_use]
pub const fn i82580_ctrl2_mdix(d: u16, mdix: Mdix) -> u16 {
    let d = d & !mii::I82580_PHY_CTRL2_MDIX_CFG_MASK;
    match mdix {
        Mdix::Mdi => d,
        Mdix::Mdix => d | mii::I82580_PHY_CTRL2_MANUAL_MDIX,
        Mdix::Auto | Mdix::Auto1000Only => d | mii::I82580_PHY_CTRL2_AUTO_MDI_MDIX,
    }
}

/// `PHPM` for `igb_set_d0_lplu_state_82580()`.
#[inline]
#[must_use]
pub const fn phpm_d0_lplu(p: Phpm, active: bool, smart_speed: SmartSpeed) -> Phpm {
    if active {
        p.with(Phpm::D0_LPLU, 1).without(Phpm::SPD)
    } else {
        let p = p.without(Phpm::D0_LPLU);
        match smart_speed {
            SmartSpeed::On => p.with(Phpm::SPD, 1),
            SmartSpeed::Off => p.without(Phpm::SPD),
            SmartSpeed::Default => p,
        }
    }
}

/// The master/slave setting a `CTRL_1000T` value encodes.
#[inline]
#[must_use]
pub const fn ms_type_from_ctrl1000(d: u16) -> MsType {
    if d & mii::CR_1000T_MS_ENABLE != 0 {
        if d & mii::CR_1000T_MS_VALUE != 0 {
            MsType::ForceMaster
        } else {
            MsType::ForceSlave
        }
    } else {
        MsType::Auto
    }
}

/// `CTRL_1000T` with `ms` applied (`HwDefault` leaves it).
#[inline]
#[must_use]
pub const fn ctrl1000_with_ms_type(d: u16, ms: MsType) -> u16 {
    match ms {
        MsType::ForceMaster => d | mii::CR_1000T_MS_ENABLE | mii::CR_1000T_MS_VALUE,
        MsType::ForceSlave => (d | mii::CR_1000T_MS_ENABLE) & !mii::CR_1000T_MS_VALUE,
        MsType::Auto => d & !mii::CR_1000T_MS_ENABLE,
        MsType::HwDefault => d,
    }
}

/// `e1000_m88_cable_length_table` lookup (`igb_get_cable_length_m88()`):
/// `(min, max)` metres for a `PHY_SPEC_STATUS` value, `None` past the end.
#[inline]
#[must_use]
pub const fn m88_cable_length(pssr: u16) -> Option<(u16, u16)> {
    const TABLE: [u16; 7] = [0, 50, 80, 110, 140, 140, 0xFF];
    let index = ((pssr & mii::M88_PSSR_CABLE_LENGTH) >> mii::M88_PSSR_CABLE_LENGTH_SHIFT) as usize;
    if index >= TABLE.len() - 1 {
        return None;
    }
    Some((TABLE[index], TABLE[index + 1]))
}

/// `igb_get_cable_length_82580()`: `PHY_DIAG_STATUS` to metres.
#[inline]
#[must_use]
pub const fn i82580_cable_length(diag: u16) -> u16 {
    (diag & mii::I82580_DSTATUS_CABLE_LENGTH) >> mii::I82580_DSTATUS_CABLE_LENGTH_SHIFT
}

/// `igb_phy_init_script_igp3()` as data.
pub const IGP3_INIT_SCRIPT: &[(u32, u16)] = &[
    (0x2F5B, 0x9018),
    (0x2F52, 0x0000),
    (0x2FB1, 0x8B24),
    (0x2FB2, 0xF8F0),
    (0x2010, 0x10B0),
    (0x2011, 0x0000),
    (0x20DD, 0x249A),
    (0x20DE, 0x00D3),
    (0x28B4, 0x04CE),
    (0x2F70, 0x29E4),
    (0x0000, 0x0140),
    (0x1F30, 0x1606),
    (0x1F31, 0xB814),
    (0x1F35, 0x002A),
    (0x1F3E, 0x0067),
    (0x1F54, 0x0065),
    (0x1F55, 0x002A),
    (0x1F56, 0x002A),
    (0x1F72, 0x3FB0),
    (0x1F76, 0xC0FF),
    (0x1F77, 0x1DEC),
    (0x1F78, 0xF9EF),
    (0x1F79, 0x0210),
    (0x1895, 0x0003),
    (0x1796, 0x0008),
    (0x1798, 0xD008),
    (0x1898, 0xD918),
    (0x187A, 0x0800),
    (0x0019, 0x008D),
    (0x001B, 0x2080),
    (0x0014, 0x0045),
    (0x0000, 0x1340),
];

/// How many looks a loop that sleeps `b.poll` between them makes within
/// `b.limit` (Linux's iteration count, at least one).
#[inline]
#[must_use]
pub fn attempts(b: Bound) -> u32 {
    (b.limit.as_nanos() / b.poll.as_nanos().max(1)).clamp(1, u128::from(u32::MAX)) as u32
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn ids_and_pure_helpers() {
        assert_eq!(phy_kind_from_id(id::IGP03E1000_E), PhyKind::Igp3);
        assert_eq!(phy_kind_from_id(id::I210_I), PhyKind::I210);
        assert_eq!(phy_kind_from_id(id::I350_I), PhyKind::I82580);
        assert_eq!(phy_kind_from_id(id::M88E1543_E), PhyKind::M88);
        assert_eq!(phy_kind_from_id(0x1234_5670), PhyKind::Unknown);
        // Full flow control with everything advertised: igb_phy_setup_autoneg
        let (adv_reg, gig) = autoneg_regs(0x0001, 0x0000, adv::ALL_SPEED_DUPLEX, FcMode::Full);
        assert_eq!(adv_reg, 0x0001 | 0x01E0 | 0x0C00);
        assert_eq!(gig, 0x0200);
        let (adv_reg, _) = autoneg_regs(0x0C01, 0, adv::ADVERTISE_100_FULL, FcMode::TxPause);
        assert_eq!(adv_reg, 0x0001 | 0x0100 | 0x0800);
        let (c, b) =
            force_speed_duplex_regs(Ctrl(0).with(Ctrl::ASDE, 1), 0x1140, adv::ADVERTISE_100_FULL);
        assert!(c.is_set(Ctrl::FRCSPD) && c.is_set(Ctrl::FRCDPX) && !c.is_set(Ctrl::ASDE));
        assert_eq!(c.get(Ctrl::SPD_SEL), Ctrl::SPD_100);
        assert!(c.is_set(Ctrl::FD));
        assert_eq!(b, 0x2100);
        let (c, b) = force_speed_duplex_regs(Ctrl(0), 0x1140, adv::ADVERTISE_10_HALF);
        assert!(!c.is_set(Ctrl::FD));
        assert_eq!(b, 0x0000);
        assert_eq!(igp_port_ctrl_mdix(0x3000, Mdix::Mdi), 0);
        assert_eq!(igp_port_ctrl_mdix(0, Mdix::Auto), 0x1000);
        assert_eq!(m88_pscr(0, Mdix::Auto, false, false), 0x60);
        assert_eq!(m88_pscr(0x62, Mdix::Mdix, true, false), 0x22);
        assert_eq!(m88_pscr(0, Mdix::Auto1000Only, false, true), 0x60);
        assert_eq!(m88_epscr(0, 2, id::M88E1111_I), 0x0070 | 0x0800);
        assert_eq!(m88_epscr(0x0F00, 1, id::M88E1111_I), 0x0070 | 0x0100);
        assert_eq!(i82580_ctrl2_mdix(0x0600, Mdix::Mdix), 0x0200);
        assert_eq!(phpm_d0_lplu(Phpm(1), true, SmartSpeed::Default).0, 2);
        assert_eq!(phpm_d0_lplu(Phpm(3), false, SmartSpeed::Off).0, 0);
        assert_eq!(ms_type_from_ctrl1000(0x1800), MsType::ForceMaster);
        assert_eq!(ctrl1000_with_ms_type(0x1800, MsType::Auto), 0x0800);
        assert_eq!(m88_cable_length(0x0080), Some((50, 80)));
        assert_eq!(m88_cable_length(0x0300), None);
        assert_eq!(i82580_cable_length(0x0190), 100);
        assert_eq!(IGP3_INIT_SCRIPT.len(), 32);
        let p = Phy::new(
            MacType::I82576,
            MediaType::Copper,
            2,
            0,
            crate::ctrl::Timeouts::LINUX.mdic_ready,
        );
        assert_eq!(p.access(), Access::Igp);
        assert_eq!(
            Phy::new(
                MacType::I210,
                MediaType::Copper,
                2,
                0,
                crate::ctrl::Timeouts::LINUX.mdic_ready
            )
            .access(),
            Access::Direct
        );
    }

    proptest! {
        #[test]
        fn autoneg_regs_keep_other_bits(a: u16, g: u16, advertised: u16, fc in 0u8..4) {
            let fc = [FcMode::None, FcMode::RxPause, FcMode::TxPause, FcMode::Full][fc as usize];
            let (na, ng) = autoneg_regs(a, g, advertised, fc);
            prop_assert_eq!(na & !0x0DE0, a & !0x0DE0);
            prop_assert_eq!(ng & !0x0300, g & !0x0300);
            prop_assert_eq!(ng & 0x0100, 0);
        }
    }
}
