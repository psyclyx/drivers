//! The PHY side of the port: the X540/X550 internal 10GBASE-T PHY over
//! clause-45 MDIO, or the SFP+ module over I2C (Linux `ixgbe_phy.c`
//! `ixgbe_identify_phy_generic()`, `ixgbe_probe_phy()`, `ixgbe_get_phy_id()`,
//! `ixgbe_get_phy_type_from_id()`, `ixgbe_setup_phy_link_generic()`,
//! `ixgbe_get_copper_speeds_supported()`,
//! `ixgbe_identify_sfp_module_generic()`; `ixgbe_82599.c`
//! `ixgbe_setup_sfp_modules_82599()`).

use eth::mmd::{MDIO_AN_10GBT_CTRL, MDIO_AN_10GBT_CTRL_ADV10G, MDIO_MMD_AN, MDIO_MMD_PMAPMD};
use hw::{Diag, Mmio, Sleep};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Result, Unsupported};
use crate::i2c::I2c;
use crate::link::{LinkSpeeds, reset_blocked};
use crate::mdio::Mdio;
use crate::quirks::MacType;
use crate::regs::CORECTL;
use crate::sem::{Semaphore, gssr};
use crate::wire::sfp::{
    self, SffId, SfpModule, SfpPolicy, SfpReject, byte, classify, wants_cable_spec, wants_sm_length,
};

/// Clause-45 registers and bits the copper path touches (`mdio.h`,
/// `ixgbe_type.h`).
pub mod reg {
    /// `MDIO_CTRL1`.
    pub const CTRL1: u16 = 0;
    /// `MDIO_DEVID1`.
    pub const DEVID1: u16 = 2;
    /// `MDIO_DEVID2`.
    pub const DEVID2: u16 = 3;
    /// `MDIO_SPEED`: PMA/PMD speed ability.
    pub const SPEED: u16 = 4;
    /// `MDIO_PMA_EXTABLE`.
    pub const PMA_EXTABLE: u16 = 11;
    /// `MDIO_AN_ADVERTISE`.
    pub const AN_ADVERTISE: u16 = 16;
    /// `IXGBE_MII_AUTONEG_VENDOR_PROVISION_1_REG`.
    pub const AN_VENDOR_PROVISION_1: u16 = 0xC400;
    /// `IXGBE_MDIO_AUTO_NEG_VENDOR_STAT`.
    pub const AN_VENDOR_STAT: u16 = 0xC800;
    /// `MDIO_AN_CTRL1_RESTART` (`BMCR_ANRESTART`).
    pub const AN_CTRL1_RESTART: u16 = 0x0200;
    /// `ADVERTISE_100HALF`.
    pub const ADVERTISE_100HALF: u16 = 0x0080;
    /// `ADVERTISE_100FULL`.
    pub const ADVERTISE_100FULL: u16 = 0x0100;
    /// `IXGBE_MII_1GBASE_T_ADVERTISE`.
    pub const ADVERTISE_1G: u16 = 0x8000;
    /// `IXGBE_MII_2_5GBASE_T_ADVERTISE`.
    pub const ADVERTISE_2_5G: u16 = 0x0400;
    /// `IXGBE_MII_5GBASE_T_ADVERTISE`.
    pub const ADVERTISE_5G: u16 = 0x0800;
    /// `MDIO_SPEED_10G`.
    pub const SPEED_10G: u16 = 0x0001;
    /// `MDIO_PMA_SPEED_1000`.
    pub const PMA_SPEED_1000: u16 = 0x0010;
    /// `MDIO_PMA_SPEED_100`.
    pub const PMA_SPEED_100: u16 = 0x0020;
    /// `MDIO_PMA_EXTABLE_10GBT`.
    pub const EXTABLE_10GBT: u16 = 0x0004;
    /// `MDIO_PMA_EXTABLE_1000BT`.
    pub const EXTABLE_1000BT: u16 = 0x0020;
}

/// PHY ids (`ixgbe_type.h`), revision bits masked.
pub mod id {
    /// `TN1010_PHY_ID`.
    pub const TN1010: u32 = 0x00A1_9410;
    /// `X540_PHY_ID`.
    pub const X540: u32 = 0x0154_0200;
    /// `X550_PHY_ID2`.
    pub const X550_2: u32 = 0x0154_0223;
    /// `X550_PHY_ID3`.
    pub const X550_3: u32 = 0x0154_0221;
    /// `X557_PHY_ID`.
    pub const X557: u32 = 0x0154_0240;
    /// `X557_PHY_ID2`.
    pub const X557_2: u32 = 0x0154_0250;
    /// `QT2022_PHY_ID`.
    pub const QT2022: u32 = 0x0043_A400;
    /// `ATH_PHY_ID`.
    pub const ATH: u32 = 0x0342_9050;
    /// `IXGBE_PHY_REVISION_MASK`.
    pub const REVISION_MASK: u32 = 0xFFFF_FFF0;
    /// `IXGBE_MAX_PHY_ADDR`.
    pub const MAX_PHY_ADDR: u8 = 32;
}

/// `enum ixgbe_phy_type`, the members this crate tells apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PhyType {
    /// Not identified yet.
    Unknown,
    /// The X540/X550 internal PHY (`ixgbe_phy_aq`).
    Aq,
    /// Teranetics TN1010 (`ixgbe_phy_tn`).
    Tn,
    /// X557 external PHY (`ixgbe_phy_x550em_ext_t`).
    X557,
    /// Another 10GBASE-T or 1000BASE-T PHY (`ixgbe_phy_cu_unknown`).
    CuUnknown,
    /// Another PHY (`ixgbe_phy_generic`).
    Generic,
    /// An SFP+ module (`ixgbe_phy_sfp_*`).
    Sfp,
    /// No PHY: backplane (`ixgbe_phy_none`).
    None,
}

/// `ixgbe_get_phy_type_from_id()`.
#[must_use]
pub const fn phy_type_from_id(id: u32) -> PhyType {
    match id {
        id::TN1010 => PhyType::Tn,
        id::X550_2 | id::X550_3 | id::X540 => PhyType::Aq,
        id::X557 | id::X557_2 => PhyType::X557,
        _ => PhyType::Unknown,
    }
}

/// The PHY of one port and what is known about it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Phy {
    /// The type.
    pub kind: PhyType,
    /// `phy.id` (revision masked) for a copper PHY; the SFF identifier
    /// for a module.
    pub id: u32,
    /// `phy.revision`.
    pub revision: u32,
    /// The clause-45 access (address found by identification).
    pub mdio: Mdio,
    /// The SFP+ bus.
    pub i2c: I2c,
    /// `phy.speeds_supported` (copper), read once.
    pub speeds_supported: LinkSpeeds,
    /// `phy.autoneg_advertised`.
    pub autoneg_advertised: LinkSpeeds,
    /// The module in the cage, once identified.
    pub sfp: Option<SfpModule>,
    /// `phy.sfp_setup_needed`: a new module whose init sequence has not
    /// run.
    pub sfp_setup_needed: bool,
}

impl Phy {
    /// A port's PHY, not yet identified.
    #[must_use]
    pub const fn new(mdio: Mdio, i2c: I2c) -> Self {
        Self {
            kind: PhyType::Unknown,
            id: 0,
            revision: 0,
            mdio,
            i2c,
            speeds_supported: LinkSpeeds::NONE,
            autoneg_advertised: LinkSpeeds::NONE,
            sfp: None,
            sfp_setup_needed: false,
        }
    }

    /// `ixgbe_identify_phy_generic()`: find the clause-45 PHY (PHY
    /// address 0..31, `DEVID1`/`DEVID2` of the PMA/PMD), record its id and
    /// type. A type nobody knows is `CuUnknown` when it can do 10GBASE-T
    /// or 1000BASE-T, `Generic` otherwise.
    pub async fn identify_copper<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<()> {
        if self.kind != PhyType::Unknown {
            return Ok(());
        }
        for addr in 0..id::MAX_PHY_ADDR {
            let m = Mdio { addr, ..self.mdio };
            let hi = m.read(hw, sem, MDIO_MMD_PMAPMD, reg::DEVID1).await?;
            let lo = m.read(hw, sem, MDIO_MMD_PMAPMD, reg::DEVID2).await?;
            // mdio45_probe(): nothing answers with all ones (or zeros).
            if (hi == 0xFFFF && lo == 0xFFFF) || (hi == 0 && lo == 0) {
                if hw.is_gone() {
                    return Err(Error::Gone);
                }
                continue;
            }
            self.mdio = m;
            let raw = (u32::from(hi) << 16) | u32::from(lo);
            self.id = raw & id::REVISION_MASK;
            self.revision = raw & !id::REVISION_MASK;
            self.kind = phy_type_from_id(self.id);
            if self.kind == PhyType::Unknown {
                let ext = m.read(hw, sem, MDIO_MMD_PMAPMD, reg::PMA_EXTABLE).await?;
                self.kind = if ext & (reg::EXTABLE_10GBT | reg::EXTABLE_1000BT) != 0 {
                    PhyType::CuUnknown
                } else {
                    PhyType::Generic
                };
            }
            return Ok(());
        }
        Err(Fault::NoPhy.into())
    }

    /// `ixgbe_get_copper_speeds_supported()`: the PMA's speed ability, plus
    /// 2.5G/5G on X550 and without 100M on X550EM.
    pub async fn copper_speeds<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
    ) -> Result<LinkSpeeds> {
        if !self.speeds_supported.is_empty() {
            return Ok(self.speeds_supported);
        }
        let ability = self.mdio.read(hw, sem, MDIO_MMD_PMAPMD, reg::SPEED).await?;
        let mut s = LinkSpeeds::NONE;
        if ability & reg::SPEED_10G != 0 {
            s = s.with(LinkSpeeds::G10);
        }
        if ability & reg::PMA_SPEED_1000 != 0 {
            s = s.with(LinkSpeeds::G1);
        }
        if ability & reg::PMA_SPEED_100 != 0 {
            s = s.with(LinkSpeeds::M100);
        }
        match hw.mac.mac {
            MacType::X550 => s = s.with(LinkSpeeds::G2_5).with(LinkSpeeds::G5),
            MacType::X550EmX | MacType::X550EmA => s = s.without(LinkSpeeds::M100),
            _ => {}
        }
        self.speeds_supported = s;
        Ok(s)
    }

    /// `ixgbe_setup_phy_link_generic()` after `ixgbe_setup_phy_link_speed_generic()`
    /// recorded `autoneg_advertised`: the 10G, 5G/2.5G/1G (vendor
    /// provisioning) and 100M advertisements as requested and supported,
    /// then restart autonegotiation unless firmware vetoes link resets.
    pub async fn setup_copper_link<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        speed: LinkSpeeds,
    ) -> Result<()> {
        self.autoneg_advertised = speed;
        let supported = self.copper_speeds(hw, sem).await?;
        let want = |s: LinkSpeeds| speed.contains(s) && supported.contains(s);
        let m = self.mdio;
        let mut r = m.read(hw, sem, MDIO_MMD_AN, MDIO_AN_10GBT_CTRL).await?;
        r &= !MDIO_AN_10GBT_CTRL_ADV10G;
        if want(LinkSpeeds::G10) {
            r |= MDIO_AN_10GBT_CTRL_ADV10G;
        }
        m.write(hw, sem, MDIO_MMD_AN, MDIO_AN_10GBT_CTRL, r).await?;
        let mut r = m
            .read(hw, sem, MDIO_MMD_AN, reg::AN_VENDOR_PROVISION_1)
            .await?;
        if hw.mac.mac == MacType::X550 {
            r &= !(reg::ADVERTISE_5G | reg::ADVERTISE_2_5G);
            if want(LinkSpeeds::G5) {
                r |= reg::ADVERTISE_5G;
            }
            if want(LinkSpeeds::G2_5) {
                r |= reg::ADVERTISE_2_5G;
            }
        }
        r &= !reg::ADVERTISE_1G;
        if want(LinkSpeeds::G1) {
            r |= reg::ADVERTISE_1G;
        }
        m.write(hw, sem, MDIO_MMD_AN, reg::AN_VENDOR_PROVISION_1, r)
            .await?;
        let mut r = m.read(hw, sem, MDIO_MMD_AN, reg::AN_ADVERTISE).await?;
        r &= !(reg::ADVERTISE_100FULL | reg::ADVERTISE_100HALF);
        if want(LinkSpeeds::M100) {
            r |= reg::ADVERTISE_100FULL;
        }
        m.write(hw, sem, MDIO_MMD_AN, reg::AN_ADVERTISE, r).await?;
        // "Blocked by MNG FW so don't reset PHY"
        if reset_blocked(hw) {
            return Ok(());
        }
        let r = m.read(hw, sem, MDIO_MMD_AN, reg::CTRL1).await?;
        m.write(hw, sem, MDIO_MMD_AN, reg::CTRL1, r | reg::AN_CTRL1_RESTART)
            .await
    }

    /// Read one module EEPROM byte at `0xA0`.
    async fn sff_byte<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        offset: u8,
        probing: bool,
    ) -> Result<u8> {
        self.i2c
            .read_byte(
                hw,
                sem,
                self.mdio.semaphore_mask,
                sfp::EEPROM_DEV_ADDR,
                offset,
                probing,
            )
            .await
    }

    /// `ixgbe_identify_sfp_module_generic()`: read the identification
    /// bytes in Linux's order (the optional ones only when Linux would)
    /// and classify them. A new module type sets `sfp_setup_needed`. No
    /// module answering is [`Fault::SfpNotPresent`] and forgets the old
    /// one; a module Linux refuses is [`Unsupported::SfpModule`].
    pub async fn identify_sfp<H: Sleep + Diag + ?Sized, M: Mmio>(
        &mut self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        lan: u8,
        policy: SfpPolicy,
    ) -> Result<SfpModule> {
        let stored = self.sfp.map(|m| m.sfp_type());
        let r = self.read_sff(hw, sem, stored.is_none()).await;
        let s = match r {
            Ok(s) => s,
            Err(Error::Device(Fault::I2c { .. })) => {
                // err_read_i2c_eeprom: sfp_type_not_present
                self.sfp = None;
                self.kind = PhyType::Unknown;
                return Err(Fault::SfpNotPresent.into());
            }
            Err(e) => return Err(e),
        };
        match classify(&s, lan, policy) {
            Ok(m) => {
                if Some(m.sfp_type()) != stored {
                    self.sfp_setup_needed = true;
                }
                self.kind = PhyType::Sfp;
                self.id = u32::from(s.identifier);
                self.sfp = Some(m);
                Ok(m)
            }
            Err(why) => {
                self.sfp = None;
                if why == SfpReject::NotSfp && s.identifier == sfp::IDENTIFIER_QSFP_PLUS {
                    return Err(Unsupported::Qsfp.into());
                }
                Err(Unsupported::SfpModule {
                    identifier: s.identifier,
                    comp_10g: s.comp_10g,
                    comp_1g: s.comp_1g,
                }
                .into())
            }
        }
    }

    async fn read_sff<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        probing: bool,
    ) -> Result<SffId> {
        let mut s = SffId {
            identifier: self.sff_byte(hw, sem, byte::IDENTIFIER, probing).await?,
            ..SffId::default()
        };
        if s.identifier != sfp::IDENTIFIER_SFP {
            return Ok(s);
        }
        s.comp_1g = self.sff_byte(hw, sem, byte::COMP_CODES_1G, false).await?;
        s.comp_10g = self.sff_byte(hw, sem, byte::COMP_CODES_10G, false).await?;
        s.cable_tech = self
            .sff_byte(hw, sem, byte::CABLE_TECHNOLOGY, false)
            .await?;
        s.bitrate_nominal = self.sff_byte(hw, sem, byte::BITRATE_NOMINAL, false).await?;
        if wants_cable_spec(&s) {
            // linux ignores this read's status.
            s.cable_spec = match self.sff_byte(hw, sem, byte::CABLE_SPEC_COMP, false).await {
                Ok(b) => b,
                Err(Error::Gone) => return Err(Error::Gone),
                Err(_) => 0,
            };
        }
        if wants_sm_length(&s) {
            s.sm_length_km = self.sff_byte(hw, sem, byte::SM_LENGTH_KM, false).await?;
            s.sm_length_100m = self.sff_byte(hw, sem, byte::SM_LENGTH_100M, false).await?;
        }
        s.oui = [
            self.sff_byte(hw, sem, byte::VENDOR_OUI_BYTE0, false)
                .await?,
            self.sff_byte(hw, sem, byte::VENDOR_OUI_BYTE1, false)
                .await?,
            self.sff_byte(hw, sem, byte::VENDOR_OUI_BYTE2, false)
                .await?,
        ];
        Ok(s)
    }
}

/// `ixgbe_setup_sfp_modules_82599()`'s register half: under `MAC_CSR_SM`,
/// each word of the init sequence after `data_offset` until
/// `IXGBE_PHY_INIT_END_NL` into `CORECTL`, words fetched with `read`.
/// Returns how many words were written.
pub async fn run_init_sequence<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    sem: &Semaphore,
    nvm: &crate::nvm::Nvm,
    data_offset: u16,
) -> Result<u32> {
    sem.acquire(hw, gssr::MAC_CSR_SM).await?;
    let mut at = data_offset;
    let mut n = 0u32;
    let r = loop {
        at = match at.checked_add(1) {
            Some(a) => a,
            None => {
                break Err(Error::Invalid(crate::Invalid::NvmRange {
                    offset: at,
                    words: 1,
                    word_size: nvm.word_size,
                }));
            }
        };
        // Within MAC_CSR_SM Linux reads with eeprom.ops.read, which takes
        // no semaphore on the 82599 (EERD).
        let w = match nvm.read_word(hw, sem, at).await {
            Ok(w) => w,
            Err(e) => break Err(e),
        };
        if w == crate::nvm::word::PHY_INIT_END_NL {
            break Ok(n);
        }
        hw.write(CORECTL, u32::from(w));
        hw.flush();
        n += 1;
    };
    sem.release(hw, gssr::MAC_CSR_SM).await;
    // "Delay obtaining semaphore again to allow FW access"
    hw.sleep(hw.t.semaphore_delay).await;
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn phy_types() {
        assert_eq!(phy_type_from_id(id::X540), PhyType::Aq);
        assert_eq!(phy_type_from_id(id::X550_3), PhyType::Aq);
        assert_eq!(phy_type_from_id(id::X557), PhyType::X557);
        assert_eq!(phy_type_from_id(0x1234_5670), PhyType::Unknown);
    }
}
