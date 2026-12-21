//! High-level WLC operations on a temporary interface session.
//! linux: `wl_cfg80211.c` wl_cfg80211_connect, wl_cfg80211_disconnect,
//! wl_set_wsec and wl_cfg80211_set_power_mgmt. Extended scans use
//! `wl_cfgscan.c` wl_run_escan.
use super::{Completion, Session};
use crate::{
    Fault, Invalid, Result,
    wire::wl::{
        Blob, Country, Request, code,
        event::Mask,
        scan::{Address, Bss, Join, Scan},
        security::{Key, Master, Settings},
    },
};
use eth::MacAddr;
use hw::{Barrier, ByteSource, Diag, DmaBuffer, Mmio, Sleep};

/// WLC interface and EPI firmware versions returned by `wlc_ver`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WlcVersion {
    /// WLC interface major version.
    pub major: u16,
    /// WLC interface minor version.
    pub minor: u16,
    /// EPI major, minor, release candidate and increment.
    pub epi: [u16; 4],
}

impl WlcVersion {
    /// Decode a complete `wl_wlc_version_t`.
    pub fn parse(data: &[u8; 16]) -> Result<Self> {
        if data.u16_at(0) != 1 || data.u16_at(2) != 16 || data.u16_at(12) == 0 {
            return Err(Fault::Response {
                code: code::GET_VAR,
            }
            .into());
        }
        Ok(Self {
            major: data.u16_at(12),
            minor: data.u16_at(14),
            epi: core::array::from_fn(|i| data.u16_at(4 + i * 2)),
        })
    }
}

pub(super) fn major(bytes: [u8; 6]) -> Result<u16> {
    if bytes.u16_at(0) != 1 || bytes.u16_at(2) < 6 {
        return Err(Fault::Response {
            code: code::GET_VAR,
        }
        .into());
    }
    Ok(bytes.u16_at(4))
}

/// Firmware scan and join parameter ABI versions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Versions {
    /// Major scan interface version.
    pub scan: u16,
    /// Major join interface version.
    pub join: u16,
}
/// IEEE 802.11 power-save policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum PowerSave {
    /// Continuously awake.
    Off = 0,
    /// Maximum power saving.
    Maximum = 1,
    /// Firmware fast power save.
    Fast = 2,
}
impl<M: Mmio, B: DmaBuffer, D: DmaBuffer, H: Barrier + Diag + Sleep + ?Sized, N: FnMut(Completion)>
    Session<'_, '_, M, B, D, H, N>
{
    /// Set the BSS index for BSS-scoped high-level commands. Interface
    /// and BSS numbering are independent. The default is the primary
    /// BSS, for which DHD omits the `bsscfg:` prefix.
    #[must_use]
    pub fn with_bss(mut self, index: u32) -> Self {
        self.bss = index;
        self
    }
    pub(super) fn scoped<'a>(&self, request: Request<'a>) -> Request<'a> {
        if self.bss == 0 {
            request
        } else {
            request.indexed(self.bss)
        }
    }
    async fn value(&mut self, name: &str, v: u32) -> Result<()> {
        self.set(self.scoped(Request::set(name, &v.to_le_bytes())))
            .await
    }
    pub(super) async fn direct(&mut self, command: u32, v: u32) -> Result<()> {
        self.set(Request::direct(command, &v.to_le_bytes())).await
    }

    /// Query the firmware's WLC interface on the primary MAC.
    /// linux: `dhd_linux.c`, `include/wlioctl.h` wl_wlc_version_t.
    pub async fn wlc_version(&mut self) -> Result<WlcVersion> {
        if self.bss != 0 || self.interface != 0 {
            return Err(Invalid::State.into());
        }
        WlcVersion::parse(&self.read(Request::get("wlc_ver", &[])).await?)
    }

    /// Query current scan and join ABI versions. Older firmware can
    /// reject these queries. Choose an explicit version when targeting
    /// such a branch.
    pub async fn versions(&mut self) -> Result<Versions> {
        let scan = major(self.read(Request::get("scan_ver", &[])).await?)?;
        let join = major(self.read(Request::get("join_ver", &[])).await?)?;
        Ok(Versions { scan, join })
    }
    /// Query the configured Ethernet address.
    pub async fn address(&mut self) -> Result<MacAddr> {
        let address = MacAddr(self.read(Request::get("cur_etheraddr", &[])).await?);
        if !address.is_valid() {
            return Err(Fault::Response {
                code: code::GET_VAR,
            }
            .into());
        }
        Ok(address)
    }
    /// Set a valid unicast address before bringing the interface up.
    pub async fn set_address(&mut self, address: MacAddr) -> Result<()> {
        if !address.is_valid() {
            return Err(Invalid::Command.into());
        }
        self.set(Request::set("cur_etheraddr", &address.0)).await
    }
    /// Download a platform-approved regulatory or power profile before
    /// enabling the radio. A failure or interruption leaves a partial
    /// download. Drain any outstanding command and restart at chunk 0.
    pub async fn load(&mut self, kind: Blob, bytes: &[u8], scratch: &mut [u8]) -> Result<()> {
        if bytes.is_empty() {
            return Err(Invalid::Command.into());
        }
        let blocks = bytes.chunks(Blob::CHUNK);
        let count = blocks.len();
        for (i, data) in blocks.enumerate() {
            let len = kind.chunk(data, i == 0, i + 1 == count, scratch)?;
            self.set(Request::set(kind.name(), &scratch[..len])).await?;
        }
        Ok(())
    }
    /// Apply a permitted regulatory profile.
    pub async fn country(&mut self, country: Country) -> Result<()> {
        self.set(Request::set("country", &country.encode())).await
    }
    /// Update the specified extended event subscriptions.
    pub async fn events(&mut self, mask: Mask, enable: bool) -> Result<()> {
        self.set(Request::set("event_msgs_ext", &mask.encode(enable)))
            .await
    }
    /// Change MAC state. Configure regulatory policy before enabling.
    pub async fn up(&mut self, enabled: bool) -> Result<()> {
        self.direct(if enabled { code::UP } else { code::DOWN }, enabled.into())
            .await
    }
    /// Select infrastructure station mode.
    pub async fn infrastructure(&mut self) -> Result<()> {
        self.direct(code::SET_INFRA, 1).await
    }
    /// Change station power saving while the PCI link remains available.
    pub async fn power_save(&mut self, mode: PowerSave) -> Result<()> {
        self.direct(code::SET_PM, mode as u32).await
    }
    /// Control firmware roaming.
    pub async fn roam(&mut self, enable: bool) -> Result<()> {
        self.set_u32("roam_off", u32::from(!enable)).await
    }
    /// Set the roam threshold in dBm, minimum improvement in dB and
    /// periodic scan interval in seconds, for all bands.
    pub async fn roam_policy(&mut self, trigger: i8, delta: u8, period: u16) -> Result<()> {
        if trigger >= 0 {
            return Err(Invalid::Command.into());
        }
        let mut bytes = [0; 8];
        bytes[4] = 3;
        for (op, value) in [
            (code::SET_ROAM_TRIGGER, i32::from(trigger)),
            (code::SET_ROAM_DELTA, i32::from(delta)),
        ] {
            bytes[..4].copy_from_slice(&value.to_le_bytes());
            self.set(Request::direct(op, &bytes)).await?;
        }
        self.direct(code::SET_ROAM_SCAN_PERIOD, period.into()).await
    }
    /// Select randomized address bits and scan classes. Validate
    /// [`Address::encode`] before calling [`Self::scan_privacy`] to enable
    /// the engine. Keep scan requests stopped until both operations
    /// succeed. On firmware rejection disable the engine again. After a
    /// timeout or cancellation, drain [`Self::finish`] before cleanup.
    pub async fn scan_address(&mut self, address: Address) -> Result<()> {
        self.set(Request::set("scanmac", &address.encode()?)).await
    }

    /// Issue an extended scan. Post event buffers first. Match results
    /// via [`crate::wire::wl::event::Event::scan`] and the sync ID.
    pub async fn scan(&mut self, scan: Scan<'_>, scratch: &mut [u8]) -> Result<()> {
        let n = scan.encode(scratch)?;
        self.set(Request::set("escan", &scratch[..n])).await
    }
    /// Apply a single negotiated RSN IE (including its header) or pass
    /// an empty slice for an open network. Stop on the first error.
    /// Only attempt the association after the complete sequence succeeds.
    pub async fn security(&mut self, ie: &[u8]) -> Result<()> {
        let settings = Settings::association(ie)?;
        self.set(self.scoped(Request::set("wpaie", ie))).await?;
        self.apply_security(settings).await
    }
    pub(super) async fn apply_security(&mut self, settings: Settings) -> Result<()> {
        self.value("auth", settings.auth).await?;
        self.value("wsec", settings.wsec).await?;
        self.set(self.scoped(Request::set("wsec_info", &settings.wsec_info())))
            .await?;
        self.value("wpa_auth", settings.wpa_auth).await?;
        self.value("mfp", settings.mfp).await?;
        if let Some(bip) = settings.bip {
            self.set(self.scoped(Request::set("bip", &bip.0.to_be_bytes())))
                .await?;
        }
        Ok(())
    }
    /// Enable or disable the embedded supplicant. When disabled the
    /// host handles EAPOL over the ordinary Ethernet rings.
    pub async fn supplicant(&mut self, enable: bool) -> Result<()> {
        self.value("sup_wpa", enable.into()).await
    }
    /// Send credentials to the embedded supplicant. Scratch is cleared
    /// before waiting for the reply.
    pub async fn master(&mut self, key: Master<'_>, scratch: &mut [u8; Master::LEN]) -> Result<()> {
        key.encode(scratch)?;
        let result = self.begin(Request::direct(code::SET_WSEC_PMK, scratch), 0);
        scratch.fill(0);
        result?;
        self.finish(&mut []).await?;
        Ok(())
    }
    /// Install or remove a temporal key. First complete outstanding
    /// EAPOL transmissions. Scratch is cleared before awaiting the reply.
    pub async fn key(&mut self, key: Key<'_>, scratch: &mut [u8; Key::LEN]) -> Result<()> {
        key.encode(scratch)?;
        let result = self.begin(self.scoped(Request::set("wsec_key", scratch)), 0);
        scratch.fill(0);
        result?;
        self.finish(&mut []).await?;
        Ok(())
    }
    /// Issue an extended join. The command reply acknowledges submission,
    /// then firmware reports progress on the event ring.
    pub async fn join(&mut self, join: Join<'_>, scratch: &mut [u8]) -> Result<()> {
        let n = join.encode(scratch)?;
        self.set(self.scoped(Request::set("join", &scratch[..n])))
            .await
    }
    /// Read the current BSS and borrow its IE block from caller storage.
    pub async fn bss<'a>(&mut self, out: &'a mut [u8]) -> Result<Bss<'a>> {
        if out.len() < 4 {
            return Err(Invalid::Command.into());
        }
        let length = (out.len() as u32).to_le_bytes();
        let len = self
            .command(Request::direct(code::GET_BSS_INFO, &length), out)
            .await?;
        let b = out[..len]
            .get(4..)
            .filter(|b| b.len() >= 8)
            .ok_or(Invalid::Event)?;
        Bss::parse(b.get(..b.u32_at(4) as usize).ok_or(Invalid::Event)?)
    }
    /// Query the current signal strength in dBm.
    pub async fn rssi(&mut self) -> Result<i32> {
        Ok(i32::from_le_bytes(
            self.read(Request::direct(code::GET_RSSI, &[0; 12])).await?,
        ))
    }
    /// Submit a disassociation request. The terminal event supplies
    /// the effective disconnect reason.
    pub async fn leave(&mut self, peer: MacAddr, reason: u16) -> Result<()> {
        if !peer.is_valid() {
            return Err(Invalid::Command.into());
        }
        let mut bytes = [0; 12];
        bytes[..2].copy_from_slice(&reason.to_le_bytes());
        bytes[4..10].copy_from_slice(&peer.0);
        self.set(Request::direct(code::DISASSOC, &bytes)).await
    }
}
