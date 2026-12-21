//! Virtual interface creation, infrastructure AP startup and teardown.
//! linux: `wl_cfgvif.c` wl_cfgvif_interface_ops, wl_cfg80211_set_ap_role,
//! wl_cfg80211_bcn_set_params and wl_cfg80211_bcn_bringup_ap. The `bss`
//! activation iovar is in `wl_cfg80211.c` wl_cfg80211_bss_up.
use super::{Completion, Session};
use crate::{
    Invalid, Result,
    wire::wl::{
        Request, code,
        interface::{Ap, Create, Created},
    },
};
use eth::MacAddr;
use hw::{Barrier, Diag, DmaBuffer, Mmio, Sleep};

impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Ask firmware for a secondary interface. Use the primary interface
    /// for this command. Post event buffers before creating and wait for
    /// [`crate::wire::wl::event::Kind::IF`] before using the new interface.
    pub async fn create_interface(&mut self, create: Create) -> Result<Created> {
        if self.interface != 0 || self.bss != 0 {
            return Err(Invalid::State.into());
        }
        let mut input = [0; 28];
        let n = create.encode(&mut input)?;
        let mut out = [0; 28];
        let n = self
            .command(Request::get("interface_create", &input[..n]), &mut out)
            .await?;
        Created::parse(&out[..n])
    }
    /// Remove the secondary BSS bound by [`Self::with_bss`] after
    /// draining its traffic and deleting flow rings.
    pub async fn remove_interface(&mut self) -> Result<()> {
        if self.bss == 0 {
            return Err(Invalid::State.into());
        }
        self.set(self.scoped(Request::set("interface_remove", &[])))
            .await
    }
    /// Bring the selected BSS up or down independently of other roles.
    pub async fn bss_up(&mut self, up: bool) -> Result<()> {
        let mut p = [0; 8];
        p[..4].copy_from_slice(&self.bss.to_le_bytes());
        p[4] = up.into();
        self.set(Request::set("bss", &p)).await
    }
    /// Select AP mode on the primary MAC. Requires a down interface.
    /// Use [`Self::create_interface`] when retaining a station role.
    pub async fn primary_ap(&mut self, enabled: bool) -> Result<()> {
        if self.bss != 0 || self.interface != 0 {
            return Err(Invalid::State.into());
        }
        self.set_u32("apsta", 0).await?;
        self.direct(code::SET_AP, enabled.into()).await
    }
    /// Apply channel, beacon, DTIM and single-suite security parameters
    /// before starting the BSS. Supply authentication material separately
    /// or run a host authenticator. A failed sequence leaves partial
    /// configuration. Keep the BSS down until the setup succeeds.
    pub async fn configure_ap(&mut self, ap: Ap<'_>) -> Result<()> {
        let (chanspec, settings) = ap.settings()?;
        self.set_u32("chanspec", chanspec.into()).await?;
        self.direct(code::SET_BEACON, ap.period.into()).await?;
        self.direct(code::SET_DTIM, ap.dtim.into()).await?;
        self.apply_security(settings).await?;
        self.infrastructure().await?;
        self.set_u32("closednet", ap.hidden.into()).await
    }
    /// Enable the AP with this SSID after role, security and key setup.
    /// Stop via [`Self::bss_up`] with `false`.
    pub async fn start_ap(&mut self, name: &[u8]) -> Result<()> {
        if name.is_empty() || name.len() > 32 {
            return Err(Invalid::Command.into());
        }
        let mut ssid = [0; 36];
        ssid[0] = name.len() as u8;
        ssid[4..4 + name.len()].copy_from_slice(name);
        self.set(Request::direct(code::SET_SSID, &ssid)).await?;
        if self.bss != 0 {
            self.bss_up(true).await?;
        }
        Ok(())
    }
    /// Apply the host authenticator's controlled-port state for a
    /// single associated station.
    pub async fn port(&mut self, peer: MacAddr, authorized: bool) -> Result<()> {
        if !peer.is_valid() {
            return Err(Invalid::Command.into());
        }
        self.set(Request::direct(
            if authorized {
                code::AUTHORIZE
            } else {
                code::DEAUTHORIZE
            },
            &peer.0,
        ))
        .await
    }
}
