//! PHY configuration at link setup (Linux `ice_main.c` `ice_init_link()`,
//! `ice_init_nvm_phy_type()`, `ice_init_phy_user_cfg()`, `ice_phy_cfg()`,
//! `ice_open_internal()`; `ice_lib.c` `ice_set_link()`; `ice_common.c`
//! `ice_aq_get_phy_caps()`, `ice_aq_set_phy_cfg()`, `ice_cfg_phy_fec()`,
//! `ice_aq_set_link_restart_an()`, `ice_fw_supports_report_dflt_cfg()`,
//! `ice_fw_supports_link_override()`).

use hw::{DmaBuffer, Hal, Mmio};

use super::Controller;
use crate::cq::Data;
use crate::error::{Error, Fault, Result, Unsupported, Wait};
use crate::wire::aq::AqRc;
use crate::wire::link::{LinkStatus, MEDIA_AVAILABLE};
use crate::wire::phy::{
    self, API_LINK_OVERRIDE, API_REPORT_DFLT_CFG, CAPS_SIZE, FcMode, FecMode, LinkRequest,
    MOD_ENFORCE_STRICT, PhyCaps, PhyCfg, ReportMode, SPEED_ALL, TOPO_UNSUPP_MEDIA, api_at_least,
};

/// The caller's link policy: what `ice_init_phy_user_cfg()` takes from
/// the capabilities unless set, and the speeds (`curr_user_speed_req`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LinkPolicy {
    /// `ICE_AQ_LINK_SPEED_*` bits to advertise.
    pub speeds: u16,
    /// FEC; `None`: what the capabilities report (`ice_caps_to_fec_mode()`).
    pub fec: Option<FecMode>,
    /// Flow control; `None`: what the capabilities report (`ice_caps_to_fc_mode()`).
    pub fc: Option<FcMode>,
}

impl LinkPolicy {
    /// Linux's: every speed, FEC and flow control from the capabilities.
    pub const LINUX: Self = Self {
        speeds: SPEED_ALL,
        fec: None,
        fc: None,
    };
}

/// What the driver learned about the PHY.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct PhyInfo {
    /// The NVM's PHY types (`pf->nvm_phy_type_lo/hi`, topology without media).
    pub nvm_phy_type: Option<(u64, u64)>,
    /// The user configuration (`phy->curr_user_phy_cfg` and the requests),
    /// once initialised (`ICE_PHY_INIT_COMPLETE`).
    pub user: Option<(PhyCfg, LinkRequest)>,
    /// Link lenient mode (`ICE_FLAG_LINK_LENIENT_MODE_ENA`).
    pub lenient: bool,
    /// Set PHY Configurations sent.
    pub applied: u32,
}

/// What [`Controller::configure_link`] did.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LinkSetup {
    /// The PHY already ran this configuration (`ice_phy_cfg()`'s early out).
    Unchanged,
    /// Set PHY Configuration sent this.
    Configured(PhyCfg),
    /// No media: the link was turned off (`ice_set_link(vsi, false)`).
    NoMedia,
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    fn api(&self) -> (u8, u8, u8) {
        let f = self.detected.fw;
        (f.api_major, f.api_minor, f.api_patch)
    }

    /// `ice_fw_supports_report_dflt_cfg()`.
    #[must_use]
    pub fn fw_reports_default_cfg(&self) -> bool {
        api_at_least(self.api(), API_REPORT_DFLT_CFG)
    }

    /// The baseline report mode: the default configuration where
    /// firmware has it, else the topology with media.
    fn base_mode(&self) -> ReportMode {
        if self.fw_reports_default_cfg() {
            ReportMode::DefaultCfg
        } else {
            ReportMode::TopoMedia
        }
    }

    /// `ice_aq_get_phy_caps(pi, false, mode, ..)`.
    pub async fn get_phy_caps<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        mode: ReportMode,
    ) -> Result<PhyCaps> {
        let d = phy::get_phy_caps(self.detected.port.lport, mode);
        self.command(hal, d, Data::Read(CAPS_SIZE as u16)).await?;
        Ok(PhyCaps::read(&self.aq.response()))
    }

    /// `ice_init_phy_user_cfg()`: the configuration and requests the link
    /// is built from, from the baseline capabilities; lenient mode where
    /// firmware supports link override and the module is not strict.
    /// (The NVM's link default override TLV is not read: see the README.)
    pub async fn init_phy_user_cfg<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
    ) -> Result<(PhyCfg, LinkRequest)> {
        if self.detected.link.link_info & MEDIA_AVAILABLE == 0 {
            return Err(Fault::NoMedia.into());
        }
        let mode = self.base_mode();
        let caps = self.get_phy_caps(hal, mode).await?;
        let lenient = api_at_least(self.api(), API_LINK_OVERRIDE)
            && caps.module_compliance_enforcement & MOD_ENFORCE_STRICT == 0;
        let pol = self.cfg.link;
        let req = LinkRequest {
            speeds: pol.speeds,
            fec: pol.fec.unwrap_or(caps.fec_mode()),
            fc: pol.fc.unwrap_or(caps.fc_mode()),
        };
        let user = (caps.to_cfg(), req);
        self.detected.phy.lenient = lenient;
        self.detected.phy.user = Some(user);
        Ok(user)
    }

    /// `ice_phy_cfg()`: compare the active configuration with the user's
    /// and, if it differs (or the link enable does), build one from the
    /// baseline capabilities and send it with automatic link update, so
    /// firmware applies it at once.
    pub async fn phy_cfg<H: Hal + ?Sized>(&mut self, hal: &H, link_en: bool) -> Result<LinkSetup> {
        let l = self.detected.link;
        if l.link_info & MEDIA_AVAILABLE == 0 {
            return Err(Fault::NoMedia.into());
        }
        if !self.detected.phy.lenient && l.topo_media_conflict == TOPO_UNSUPP_MEDIA {
            return Err(Unsupported::Media.into());
        }
        let user = match self.detected.phy.user {
            Some(u) => u,
            None => self.init_phy_user_cfg(hal).await?,
        };
        let active = self.get_phy_caps(hal, ReportMode::ActiveCfg).await?;
        if link_en == active.link_enabled() && active.equals_cfg(&user.0) {
            return Ok(LinkSetup::Unchanged);
        }
        let mode = self.base_mode();
        let base = self.get_phy_caps(hal, mode).await?;
        // ice_cfg_phy_fec() reads the baseline once more
        let fec_base = self.get_phy_caps(hal, mode).await?;
        let cfg = phy::build_cfg(&base, &fec_base, &user.1, link_en);
        let buf = cfg.encode();
        let lport = self.detected.port.lport;
        match self
            .command(hal, phy::set_phy_cfg(lport), Data::Write(&buf))
            .await
        {
            // linux: LIBIE_AQ_RC_EMODE (manageability owns the link) is success
            Ok(_)
            | Err(Error::Device(Fault::Command {
                rc: AqRc::Emode, ..
            })) => {}
            Err(e) => return Err(e),
        }
        self.detected.phy.user = Some((cfg, user.1));
        self.detected.phy.applied += 1;
        Ok(LinkSetup::Configured(cfg))
    }

    /// `ice_set_link()`: Restart Autonegotiation with the link enabled or
    /// disabled; manageability owning the link (`EMODE`) is not an error.
    pub async fn set_link<H: Hal + ?Sized>(&mut self, hal: &H, ena: bool) -> Result<()> {
        let d = phy::restart_an(self.detected.port.lport, ena);
        match self.command(hal, d, Data::None).await {
            Ok(_)
            | Err(Error::Device(Fault::Command {
                rc: AqRc::Emode, ..
            })) => Ok(()),
            Err(e) => Err(e),
        }
    }

    /// Link setup as Linux does it at probe and open: the NVM's PHY types
    /// once (`ice_init_nvm_phy_type()`, failure ignored), fresh link
    /// status (`ice_update_link_info()`), and with media the user
    /// configuration (`ice_init_phy_user_cfg()`) and `ice_phy_cfg(vsi,
    /// enable)`; without media the link is turned off
    /// (`ice_open_internal()`). The link status event reports the result.
    pub async fn configure_link<H: Hal + ?Sized>(
        &mut self,
        hal: &H,
        enable: bool,
    ) -> Result<LinkSetup> {
        self.require(matches!(
            self.state,
            super::State::Discovered | super::State::Ready
        ))?;
        if self.detected.phy.nvm_phy_type.is_none() {
            match self.get_phy_caps(hal, ReportMode::TopoNoMedia).await {
                Ok(c) => self.detected.phy.nvm_phy_type = Some((c.phy_type_low, c.phy_type_high)),
                Err(Error::Gone) => return Err(Error::Gone),
                Err(e) => hw::ignore(hal, Wait::LinkInit, Err::<(), _>(e)),
            }
        }
        // ice_update_link_info(): ice_aq_get_link_info(pi, true, ..)
        let s: LinkStatus = self.get_link(hal, true).await?;
        if s.link_info & MEDIA_AVAILABLE == 0 {
            self.set_link(hal, false).await?;
            return Ok(LinkSetup::NoMedia);
        }
        if self.detected.phy.user.is_none() {
            self.init_phy_user_cfg(hal).await?;
        }
        self.phy_cfg(hal, enable).await
    }
}
