//! WMI scan and remain-on-channel requests.
//!
//! linux: ath10k_wmi_start_scan_init, ath10k_wmi_tlv_op_gen_start_scan,
//! ath10k_wmi_tlv_op_gen_stop_scan and ath10k_hw_scan.
use super::{
    Command, PARAM, address, checked_vdev,
    ids::{cmd, tag},
    single,
};
use crate::Result;
use eth::MacAddr;
use qca_fw::wmi::tag::{ARRAY_BYTE, ARRAY_FIXED_STRUCT, ARRAY_UINT32};
use wlan::{Band, Channel, Elements};

/// One host scan and its matching event identifiers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Id {
    /// Interface index.
    pub vdev: u8,
    /// Host scan number, twelve bits.
    pub scan: u16,
    /// Host requestor, twelve bits.
    pub owner: u16,
}
impl Id {
    /// Default Linux identifiers.
    #[must_use]
    pub const fn linux(vdev: u8) -> Self {
        Self {
            vdev,
            scan: 0,
            owner: 1,
        }
    }

    pub(super) fn words(self) -> Result<[u32; 3]> {
        if self.scan > 0xfff || self.owner > 0xfff {
            return Err(PARAM);
        }
        Ok([
            0xa000 | u32::from(self.scan),
            0xa000 | u32::from(self.owner),
            checked_vdev(self.vdev)?,
        ])
    }
    /// Stop just this scan. Linux's stop-one union also places the
    /// unprefixed scan number in the vdev field.
    pub fn stop(self, out: &mut [u8]) -> Result<usize> {
        let [scan, owner, _] = self.words()?;
        single(
            out,
            cmd::STOP_SCAN,
            tag::STOP_SCAN_CMD,
            &[owner, scan, 0, u32::from(self.scan)],
        )
    }
}

/// Firmware timing in milliseconds, independent of host wait bounds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Timing {
    /// Active dwell time.
    pub active: u32,
    /// Passive dwell time.
    pub passive: u32,
    /// Rest interval limits between dwells.
    pub rest: [u32; 2],
    /// Stop the target scan after this long.
    pub maximum: u32,
    /// Probe delay.
    pub probe_delay: u32,
    /// Burst duration or zero for normal scanning.
    pub burst: u32,
}
impl Timing {
    /// Default active and passive dwell profile.
    pub const LINUX: Self = Self {
        active: 50,
        passive: 150,
        rest: [50, 500],
        maximum: 20_000,
        probe_delay: 5,
        burst: 0,
    };
}

/// A bounded scan. Channel and BSSID arrays may be empty for firmware
/// defaults. An empty SSID *list* selects passive scanning, and a single
/// empty SSID selects wildcard active scanning.
#[derive(Clone, Copy, Debug)]
pub struct Scan<'a> {
    /// Event routing.
    pub id: Id,
    /// Firmware dwell limits.
    pub timing: Timing,
    /// Channels from the caller's current regulatory list.
    pub channels: &'a [Channel],
    /// Up to 16 SSIDs.
    pub ssids: &'a [&'a [u8]],
    /// Up to four BSSIDs.
    pub bssids: &'a [MacAddr],
    /// Additional probe information elements.
    pub extra: &'a [u8],
    /// Optional source address and fixed-bit mask for scan privacy.
    pub privacy: Option<(MacAddr, MacAddr)>,
    /// Remain on one channel, delivering probe requests to the host.
    pub remain: bool,
}
impl<'a> Scan<'a> {
    /// Passive scan of the requested channels.
    #[must_use]
    pub const fn passive(id: Id, channels: &'a [Channel]) -> Self {
        Self {
            id,
            timing: Timing::LINUX,
            channels,
            ssids: &[],
            bssids: &[MacAddr::BROADCAST],
            extra: &[],
            privacy: None,
            remain: false,
        }
    }
    /// Encode the complete request. The second and third arrays share
    /// a tag and have distinct element sizes.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let [scan, owner, vdev] = self.id.words()?;
        let t = self.timing;
        if self.channels.len() > 64
            || self.ssids.len() > 16
            || self.bssids.len() > 4
            || self.extra.len() > 256
            || self.ssids.iter().any(|s| s.len() > 32)
            || self.channels.iter().any(|c| c.band() == Band::Ghz6)
            || self
                .bssids
                .iter()
                .any(|a| !a.is_valid() && !a.is_broadcast())
            || self.remain && (self.channels.len() != 1 || !self.ssids.is_empty())
            || t.rest[0] > t.rest[1]
            || t.active == 0
            || t.passive == 0
            || t.maximum == 0
            || self
                .privacy
                .is_some_and(|(a, m)| a.is_multicast() || !m.is_multicast())
        {
            return Err(PARAM);
        }
        Elements::new(self.extra).validate().map_err(|_| PARAM)?;
        let mut flags = 0x10;
        // WMI-TLV inverts WMI_SCAN_FILTER_PROBE_REQ.
        if !self.remain {
            flags |= 0x20;
        }
        if self.ssids.is_empty() {
            flags |= 1;
        }
        if self.privacy.is_some() {
            flags |= 1 << 12;
        }
        let (mac, mask) = self.privacy.unwrap_or((MacAddr::ZERO, MacAddr::ZERO));
        let [low, high] = address(mac);
        let [lo_mask, hi_mask] = address(mask);
        let mut w = Command::new(out, cmd::START_SCAN)?;
        #[rustfmt::skip]
        let hdr=[
            scan,owner,vdev,1,0x11f,t.active,t.passive,t.rest[0],t.rest[1],
            0,0,0,t.maximum,t.probe_delay,flags,t.burst,
            self.channels.len() as u32,self.bssids.len() as u32,self.ssids.len() as u32,
            self.extra.len() as u32,3,low,high,lo_mask,hi_mask,
        ];
        w.words(tag::START_SCAN_CMD, &hdr)?;
        let channels = w.reserve(ARRAY_UINT32, self.channels.len() * 4)?;
        for (out, ch) in channels
            .as_chunks_mut::<4>()
            .0
            .iter_mut()
            .zip(self.channels)
        {
            *out = u32::from(ch.mhz()).to_le_bytes();
        }
        let ssids = w.reserve(ARRAY_FIXED_STRUCT, self.ssids.len() * 36)?;
        for (out, ssid) in ssids.as_chunks_mut::<36>().0.iter_mut().zip(self.ssids) {
            out[..4].copy_from_slice(&(ssid.len() as u32).to_le_bytes());
            out[4..4 + ssid.len()].copy_from_slice(ssid);
        }
        let bssids = w.reserve(ARRAY_FIXED_STRUCT, self.bssids.len() * 8)?;
        for (out, bssid) in bssids.as_chunks_mut::<8>().0.iter_mut().zip(self.bssids) {
            out[..6].copy_from_slice(&bssid.0);
        }
        w.bytes(ARRAY_BYTE, self.extra)?;
        Ok(w.finish())
    }
}
