//! MAC link: speeds, the `LINKS` decode, and the 82599 `AUTOC` link
//! machine (Linux `ixgbe_common.c` `ixgbe_check_mac_link_generic()`;
//! `ixgbe_82599.c` `ixgbe_get_link_capabilities_82599()`,
//! `ixgbe_setup_mac_link_82599()`, `prot_autoc_write_82599()`,
//! `ixgbe_reset_pipeline_82599()`).
//!
//! The decisions are pure functions over register values
//! ([`decode_links`], [`autoc_capabilities`], [`autoc_for_speed`]); the
//! register sequences that apply them are [`Autoc`]'s async methods.

use eth::Speed;
use hw::{Diag, Mmio, Sleep, flags, wait};

use crate::ctx::Hw;
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::quirks::MacType;
use crate::regs::{
    ANLP1, ANLP1_AN_STATE_MASK, AUTOC, AUTOC2, Autoc, LINKS, Links, MMNGC, MMNGC_MNG_VETO, autoc2,
};
use crate::sem::{Semaphore, gssr};
use crate::wire::sfp::SfpKind;

flags! {
    /// `ixgbe_link_speed`: a set of full-duplex speeds, bit for bit
    /// Linux's `IXGBE_LINK_SPEED_*`.
    pub struct LinkSpeeds(u32) {
        /// `IXGBE_LINK_SPEED_10_FULL`.
        M10 = 1, "IXGBE_LINK_SPEED_10_FULL";
        /// `IXGBE_LINK_SPEED_100_FULL`.
        M100 = 3, "IXGBE_LINK_SPEED_100_FULL";
        /// `IXGBE_LINK_SPEED_1GB_FULL`.
        G1 = 5, "IXGBE_LINK_SPEED_1GB_FULL";
        /// `IXGBE_LINK_SPEED_10GB_FULL`.
        G10 = 7, "IXGBE_LINK_SPEED_10GB_FULL";
        /// `IXGBE_LINK_SPEED_2_5GB_FULL`.
        G2_5 = 10, "IXGBE_LINK_SPEED_2_5GB_FULL";
        /// `IXGBE_LINK_SPEED_5GB_FULL`.
        G5 = 11, "IXGBE_LINK_SPEED_5GB_FULL";
    }
}

impl LinkSpeeds {
    /// The one speed of a single-member set.
    #[must_use]
    pub const fn single(self) -> Option<Speed> {
        Some(match self.0 {
            x if x == Self::M10.0 => Speed::M10,
            x if x == Self::M100.0 => Speed::M100,
            x if x == Self::G1.0 => Speed::M1000,
            x if x == Self::G2_5.0 => Speed::M2500,
            x if x == Self::G5.0 => Speed::M5000,
            x if x == Self::G10.0 => Speed::M10000,
            _ => return None,
        })
    }
}

/// What `LINKS` says (`ixgbe_check_mac_link_generic()` without waiting).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkStatus {
    /// `LINKS.UP`.
    pub up: bool,
    /// The speed, `None` for `IXGBE_LINK_SPEED_UNKNOWN`.
    pub speed: Option<Speed>,
}

/// Decode `LINKS` for a MAC (`ixgbe_check_mac_link_generic()`'s speed
/// switch): 10G, 1G, 100M, with X550's non-standard flag turning 10G into
/// 2.5G and 100M into 5G, and the X550EM_a 1G-T ids' "10M" encoding.
#[inline]
#[must_use]
pub const fn decode_links(links: Links, mac: MacType, ten_meg_capable: bool) -> LinkStatus {
    let non_std = links.is_set(Links::SPEED_NON_STD) && mac.at_least(MacType::X550);
    let speed = match links.get(Links::SPEED_82599) {
        3 => Some(if non_std { Speed::M2500 } else { Speed::M10000 }),
        2 => Some(Speed::M1000),
        1 => Some(if non_std { Speed::M5000 } else { Speed::M100 }),
        _ => {
            if ten_meg_capable {
                Some(Speed::M10)
            } else {
                None
            }
        }
    };
    LinkStatus {
        up: links.is_set(Links::UP),
        speed,
    }
}

/// `ixgbe_get_link_capabilities_82599()`: the speeds and whether the
/// link autonegotiates, from the module kind (1G modules and 10G BX
/// decide alone) or the NVM's `AUTOC` (`orig_autoc`). `multispeed` adds
/// both fibre speeds with autonegotiation ("autotry").
#[must_use = "the capabilities"]
pub fn autoc_capabilities(
    autoc: Autoc,
    module: Option<SfpKind>,
    multispeed: bool,
) -> core::result::Result<(LinkSpeeds, bool), Fault> {
    if let Some(k) = module {
        if k.is_1g() {
            return Ok((LinkSpeeds::G1, true));
        }
        if matches!(k, SfpKind::Bx10g) {
            return Ok((LinkSpeeds::G10, false));
        }
    }
    let supp = |a: Autoc| {
        let mut s = LinkSpeeds::NONE;
        if a.is_set(Autoc::KR_SUPP) || a.is_set(Autoc::KX4_SUPP) {
            s = s.with(LinkSpeeds::G10);
        }
        if a.is_set(Autoc::KX_SUPP) {
            s = s.with(LinkSpeeds::G1);
        }
        s
    };
    let (mut speed, mut autoneg) = match autoc.get(Autoc::LMS) {
        Autoc::LMS_1G_LINK_NO_AN => (LinkSpeeds::G1, false),
        Autoc::LMS_10G_LINK_NO_AN | Autoc::LMS_10G_SERIAL => (LinkSpeeds::G10, false),
        Autoc::LMS_1G_AN => (LinkSpeeds::G1, true),
        Autoc::LMS_KX4_KX_KR | Autoc::LMS_KX4_KX_KR_1G_AN => (supp(autoc), true),
        Autoc::LMS_KX4_KX_KR_SGMII => (supp(autoc).with(LinkSpeeds::M100), true),
        Autoc::LMS_SGMII_1G_100M => (LinkSpeeds::G1.with(LinkSpeeds::M100), false),
        _ => return Err(Fault::LinkMode { autoc: autoc.0 }),
    };
    if multispeed {
        speed = speed.with(LinkSpeeds::G10).with(LinkSpeeds::G1);
        autoneg = true;
    }
    Ok((speed, autoneg))
}

/// `ixgbe_setup_mac_link_82599()`'s new `AUTOC`: on a KX4/KX/KR link
/// mode, the support bits for the requested speeds (KX4 and KR as the
/// NVM's `orig_autoc` allows, KR not while SmartSpeed is active); on SFI,
/// switch `LMS` between 1G and 10G serial when the other is requested and
/// `AUTOC2` says the 10G PMA is SFI.
#[must_use]
pub const fn autoc_for_speed(
    current: Autoc,
    orig: Autoc,
    autoc2: u32,
    speed: LinkSpeeds,
    autoneg: bool,
    smart_speed_active: bool,
) -> Autoc {
    let mut autoc = current;
    let link_mode = current.get(Autoc::LMS);
    let pma_1g_sfi = current.get(Autoc::PMA_PMD_1G) == 0;
    let pma_10g_sfi = autoc2 & autoc2::PMA_PMD_10G_SERIAL_MASK == autoc2::PMA_PMD_10G_SFI;
    if matches!(
        link_mode,
        Autoc::LMS_KX4_KX_KR | Autoc::LMS_KX4_KX_KR_1G_AN | Autoc::LMS_KX4_KX_KR_SGMII
    ) {
        autoc = autoc
            .without(Autoc::KX4_SUPP)
            .without(Autoc::KX_SUPP)
            .without(Autoc::KR_SUPP);
        if speed.contains(LinkSpeeds::G10) {
            if orig.is_set(Autoc::KX4_SUPP) {
                autoc = autoc.with(Autoc::KX4_SUPP, 1);
            }
            if orig.is_set(Autoc::KR_SUPP) && !smart_speed_active {
                autoc = autoc.with(Autoc::KR_SUPP, 1);
            }
        }
        if speed.contains(LinkSpeeds::G1) {
            autoc = autoc.with(Autoc::KX_SUPP, 1);
        }
    } else if pma_1g_sfi && matches!(link_mode, Autoc::LMS_1G_LINK_NO_AN | Autoc::LMS_1G_AN) {
        // "Switch from 1G SFI to 10G SFI if requested"
        if speed.0 == LinkSpeeds::G10.0 && pma_10g_sfi {
            autoc = autoc.with(Autoc::LMS, Autoc::LMS_10G_SERIAL);
        }
    } else if pma_10g_sfi && link_mode == Autoc::LMS_10G_SERIAL {
        // "Switch from 10G SFI to 1G SFI if requested"
        if speed.0 == LinkSpeeds::G1.0 && pma_1g_sfi {
            autoc = autoc.with(
                Autoc::LMS,
                if autoneg {
                    Autoc::LMS_1G_AN
                } else {
                    Autoc::LMS_1G_LINK_NO_AN
                },
            );
        }
    }
    autoc
}

/// Is a KX4/KX/KR link mode (the ones whose autonegotiation Linux waits
/// for)?
#[inline]
#[must_use]
pub const fn lms_is_kx(autoc: Autoc) -> bool {
    matches!(
        autoc.get(Autoc::LMS),
        Autoc::LMS_KX4_KX_KR | Autoc::LMS_KX4_KX_KR_1G_AN | Autoc::LMS_KX4_KX_KR_SGMII
    )
}

/// `ixgbe_check_reset_blocked()`: firmware vetoes link resets
/// (`MMNGC.MNG_VETO`).
pub fn reset_blocked<H: Sleep + Diag + ?Sized, M: Mmio>(hw: &Hw<'_, H, M>) -> bool {
    hw.read(MMNGC) & MMNGC_MNG_VETO != 0 && hw.read(MMNGC) != u32::MAX
}

/// `ixgbe_check_mac_link_generic()` without waiting: `LINKS`, read
/// twice ("clear the old state").
pub fn check_link<H: Sleep + Diag + ?Sized, M: Mmio>(
    hw: &Hw<'_, H, M>,
    ten_meg_capable: bool,
) -> Result<LinkStatus> {
    let _ = hw.read(LINKS);
    let links = hw.read(LINKS);
    if links.is_all_ones() {
        return Err(Error::Gone);
    }
    Ok(decode_links(links, hw.mac.mac, ten_meg_capable))
}

/// The 82599 `AUTOC` state the driver keeps: the NVM defaults from the
/// first reset (`mac.orig_autoc`/`orig_autoc2`), and whether firmware's
/// link state machine (LESM) needs `MAC_CSR_SM` around writes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Autoc82599 {
    /// `mac.orig_autoc`, once stored.
    pub orig: Option<(Autoc, u32)>,
    /// `ixgbe_verify_lesm_fw_enabled_82599()`, read at attach.
    pub lesm: bool,
}

impl Autoc82599 {
    /// `ixgbe_reset_pipeline_82599()`: enable link if the NVM disabled it,
    /// write `AUTOC` with `LMS` bit 2 toggled and `AN_RESTART`, wait for
    /// the autonegotiation state machine to leave state 0, then write the
    /// original `LMS` with `AN_RESTART`.
    pub async fn reset_pipeline<H: Sleep + Diag + ?Sized, M: Mmio>(
        hw: &Hw<'_, H, M>,
    ) -> Result<()> {
        let a2 = hw.read(AUTOC2);
        if a2 & autoc2::LINK_DISABLE_MASK != 0 && a2 != u32::MAX {
            hw.write(AUTOC2, a2 & !autoc2::LINK_DISABLE_MASK);
            hw.flush();
        }
        let autoc = hw.read(AUTOC).with(Autoc::AN_RESTART, 1);
        hw.write(AUTOC, Autoc(autoc.0 ^ (0x4 << 13)));
        // "Wait for AN to leave state 0": usleep_range(4000, 8000) first.
        hw.sleep(hw.t.an_state.poll).await;
        let r = wait::until(hw.hal, Wait::AnState, hw.t.an_state, || {
            let v = hw.read(ANLP1);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            (v & ANLP1_AN_STATE_MASK != 0).then_some(Ok(()))
        })
        .await;
        hw.write(AUTOC, autoc);
        hw.flush();
        r?
    }

    /// `prot_autoc_write_82599()`: unless firmware vetoes link resets,
    /// write `AUTOC` (under `MAC_CSR_SM` with LESM) and reset the pipeline.
    pub async fn write<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        autoc: Autoc,
    ) -> Result<()> {
        if reset_blocked(hw) {
            return Ok(());
        }
        if self.lesm {
            sem.acquire(hw, gssr::MAC_CSR_SM).await?;
        }
        hw.write(AUTOC, autoc);
        let r = Self::reset_pipeline(hw).await;
        if self.lesm {
            sem.release(hw, gssr::MAC_CSR_SM).await;
        }
        r
    }

    /// `ixgbe_setup_mac_link_82599()`: the requested speeds within the
    /// capabilities, the new `AUTOC` written if it changed, the backplane
    /// autonegotiation awaited when `wait`, then the 50 ms "filter out
    /// noises" pause.
    pub async fn setup_mac_link<H: Sleep + Diag + ?Sized, M: Mmio>(
        &self,
        hw: &Hw<'_, H, M>,
        sem: &Semaphore,
        speed: LinkSpeeds,
        module: Option<SfpKind>,
        multispeed: bool,
        wait_an: bool,
    ) -> Result<()> {
        let a2 = hw.read(AUTOC2);
        let current = hw.read(AUTOC);
        if current.is_all_ones() {
            return Err(Error::Gone);
        }
        let orig = self.orig.map_or(current, |(o, _)| o);
        let (caps, autoneg) =
            autoc_capabilities(orig, module, multispeed).map_err(Error::Device)?;
        let speed = LinkSpeeds(speed.0 & caps.0);
        if speed.is_empty() {
            return Err(Invalid::LinkSpeed(speed.0).into());
        }
        let autoc = autoc_for_speed(current, orig, a2, speed, autoneg, false);
        if autoc == current {
            return Ok(());
        }
        self.write(hw, sem, autoc).await?;
        if wait_an && lms_is_kx(current) {
            wait::bit(
                hw.hal,
                Wait::KxAnComplete,
                hw.regs,
                LINKS,
                Links::KX_AN_COMP,
                true,
                hw.t.kx_an_complete,
            )
            .await?;
        }
        hw.sleep(hw.t.mac_link_settle).await;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn links_decode_follows_linux() {
        let l = |s, up, ns| {
            Links(0)
                .with(Links::SPEED_82599, s)
                .with(Links::UP, u32::from(up))
                .with(Links::SPEED_NON_STD, u32::from(ns))
        };
        let d = |v, m| decode_links(v, m, false);
        assert_eq!(
            d(l(3, true, false), MacType::I82599),
            LinkStatus {
                up: true,
                speed: Some(Speed::M10000)
            }
        );
        assert_eq!(
            d(l(3, true, true), MacType::X540).speed,
            Some(Speed::M10000)
        );
        assert_eq!(d(l(3, true, true), MacType::X550).speed, Some(Speed::M2500));
        assert_eq!(d(l(1, true, true), MacType::X550).speed, Some(Speed::M5000));
        assert_eq!(
            d(l(2, false, false), MacType::X540),
            LinkStatus {
                up: false,
                speed: Some(Speed::M1000)
            }
        );
        assert_eq!(d(l(0, true, false), MacType::X550EmA).speed, None);
        assert_eq!(
            decode_links(l(0, true, false), MacType::X550EmA, true).speed,
            Some(Speed::M10)
        );
    }

    #[test]
    fn autoc_capabilities_and_speed_switch() {
        let serial = Autoc(0).with(Autoc::LMS, Autoc::LMS_10G_SERIAL);
        assert_eq!(
            autoc_capabilities(serial, None, false),
            Ok((LinkSpeeds::G10, false))
        );
        assert_eq!(
            autoc_capabilities(serial, Some(SfpKind::Sx1g), false),
            Ok((LinkSpeeds::G1, true))
        );
        assert_eq!(
            autoc_capabilities(serial, None, true),
            Ok((LinkSpeeds::G10 | LinkSpeeds::G1, true))
        );
        let kx = Autoc(0)
            .with(Autoc::LMS, Autoc::LMS_KX4_KX_KR)
            .with(Autoc::KX4_SUPP, 1)
            .with(Autoc::KX_SUPP, 1)
            .with(Autoc::KR_SUPP, 1);
        assert_eq!(
            autoc_capabilities(kx, None, false),
            Ok((LinkSpeeds::G10 | LinkSpeeds::G1, true))
        );
        // 1G only on a KX link: KX4 and KR cleared.
        let a = autoc_for_speed(kx, kx, 0, LinkSpeeds::G1, true, false);
        assert!(
            a.is_set(Autoc::KX_SUPP) && !a.is_set(Autoc::KX4_SUPP) && !a.is_set(Autoc::KR_SUPP)
        );
        // 10G SFI to 1G SFI with autoneg.
        let a = autoc_for_speed(
            serial,
            serial,
            autoc2::PMA_PMD_10G_SFI,
            LinkSpeeds::G1,
            true,
            false,
        );
        assert_eq!(a.get(Autoc::LMS), Autoc::LMS_1G_AN);
        // and back.
        let b = autoc_for_speed(
            a,
            serial,
            autoc2::PMA_PMD_10G_SFI,
            LinkSpeeds::G10,
            true,
            false,
        );
        assert_eq!(b.get(Autoc::LMS), Autoc::LMS_10G_SERIAL);
        // unchanged when nothing to switch.
        assert_eq!(
            autoc_for_speed(
                serial,
                serial,
                autoc2::PMA_PMD_10G_SFI,
                LinkSpeeds::G10,
                false,
                false
            ),
            serial
        );
        assert!(
            autoc_capabilities(
                Autoc(0).with(Autoc::LMS, 7).with(Autoc::KR_SUPP, 1),
                None,
                false
            )
            .unwrap()
            .0
            .contains(LinkSpeeds::M100)
        );
    }
}
