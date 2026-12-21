//! Scheduled discovery of preferred networks (PFN).
//!
//! linux: `dhd_pno.c` _dhd_pno_set, _dhd_pno_add_ssid, _dhd_pno_cfg,
//! `wl_cfgscan.c` wl_cfg80211_sched_scan_start and `include/wlioctl.h`.
//! This path requests full scan results. It does not auto-associate.
mod result;
use super::{
    channel,
    scan::{half, ssid, word},
};
use crate::{Invalid, Result, Unsupported};
use hw::ByteSource;
pub use result::{Location, Match, Matches, Notice};
use wlan::{Band, Channel, Definition};

/// Downstream maximum number of preferred SSIDs in one `pfn_add`.
pub const MAX_NETWORKS: usize = 16;
/// WL_NUMCHANNELS, the fixed `pfn_cfg` array length.
pub const MAX_CHANNELS: usize = 64;
/// Bytes in `wl_pfn_cfg_t`.
pub const CONFIG_BYTES: usize = 12 + MAX_CHANNELS * 2;
/// Maximum `pfn_set` response size.
pub const PARAM_BYTES: usize = 28;
const ENTRY: usize = 56;

/// Negotiated parameters ABI. Independent of the channel-list format.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Version {
    /// 32-bit version, 24 bytes.
    V2,
    /// Version and length pair, 28 bytes.
    V3,
}
impl Version {
    /// Decode a `pfn_set` query. Only BCME_UNSUPPORTED from the query
    /// itself can also select the older ABI.
    pub fn parse(data: &[u8]) -> Result<Self> {
        if data.len() >= 4 {
            match data.u32_at(0) {
                2 => return Ok(Self::V2),
                0x001c_0003 => return Ok(Self::V3),
                _ => (),
            }
        }
        Err(Unsupported::Ipc.into())
    }
}
/// Firmware encoding of individual scan channels.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Format {
    /// Legacy channel numbers with no band indication.
    Number,
    /// Band and 20 MHz primary channel in a chanspec.
    Chanspec,
}
impl Format {
    /// linux: DHD_PNO_CHSPEC_SUPPORT_VER.
    #[must_use]
    pub const fn for_major(wlc_major: u16) -> Self {
        if wlc_major >= 14 {
            Self::Chanspec
        } else {
            Self::Number
        }
    }
    fn encode(self, c: Channel) -> Result<u16> {
        let definition = Definition::single(c).ok_or(Invalid::Channel)?;
        match self {
            Self::Chanspec => channel::encode(definition),
            Self::Number if c.band() != Band::Ghz6 => Ok(u16::from(c.number())),
            Self::Number => Err(Invalid::Channel.into()),
        }
    }
}

/// One SSID match, irrespective of authentication and cipher.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Network<'a> {
    /// One to 32 bytes, including arbitrary binary names.
    pub ssid: &'a [u8],
    /// Probe a hidden SSID.
    pub hidden: bool,
    /// Inclusive minimum RSSI in dBm. Zero on the wire means no filter.
    pub minimum: Option<i8>,
}
/// Immutable request retained for the duration of setup and cancellation.
#[derive(Clone, Copy, Debug)]
pub struct Plan<'a> {
    /// Base interval in seconds.
    pub interval: u32,
    /// Number of intervals before an adaptive frequency change.
    pub repeat: u8,
    /// Maximum power of two by which the base period may increase.
    /// Set to zero for fixed-period scans.
    pub exponent: u8,
    /// Network names in preference order.
    pub networks: &'a [Network<'a>],
    /// Allowed primary channels. Empty delegates selection to firmware.
    pub channels: &'a [Channel],
    /// Channel list wire encoding.
    pub format: Format,
}
impl Plan<'_> {
    /// Validate every operation before publishing a disable or clear.
    /// Return the largest scratch requirement, excluding iovar names.
    pub fn validate(self) -> Result<usize> {
        if self.interval == 0
            || self.exponent > 30
            || self.interval > (i32::MAX as u32 >> self.exponent)
            || (self.exponent != 0 && self.repeat == 0)
            || !(1..=MAX_NETWORKS).contains(&self.networks.len())
            || self
                .networks
                .iter()
                .any(|n| !(1..=32).contains(&n.ssid.len()) || n.minimum.is_some_and(|r| r >= 0))
        {
            return Err(Invalid::Command.into());
        }
        if self.channels.len() > MAX_CHANNELS {
            return Err(Invalid::Channel.into());
        }
        for &c in self.channels {
            self.format.encode(c)?;
        }
        Ok(CONFIG_BYTES.max(self.networks.len() * ENTRY))
    }
    /// Encode `pfn_set`. Use `repeat` together with a nonzero exponent
    /// for adaptive backoff. Both formats report a full BSS per match.
    pub fn parameters(self, revision: Version, out: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let n = match revision {
            Version::V2 => 24,
            Version::V3 => PARAM_BYTES,
        };
        let bytes = out.get_mut(..n).ok_or(Invalid::Command)?;
        bytes.fill(0);
        match revision {
            Version::V2 => word(bytes, 0, 2),
            Version::V3 => {
                half(bytes, 0, 3);
                half(bytes, 2, PARAM_BYTES as u16);
            }
        }
        word(bytes, 4, self.interval);
        // PFN_LIST_ORDER, immediate scan, separate reports, full scan result.
        let adaptive = u16::from(self.exponent != 0) << 6;
        half(bytes, 12, 0x1808 | adaptive);
        bytes[18] = self.repeat;
        bytes[19] = self.exponent;
        Ok(n)
    }
    /// Encode `pfn_add`, an array of `wl_pfn_t` without a leading count.
    pub fn encode_networks(self, out: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let count = self.networks.len() * ENTRY;
        let bytes = out.get_mut(..count).ok_or(Invalid::Command)?;
        bytes.fill(0);
        for (n, dst) in self.networks.iter().zip(bytes.as_chunks_mut::<ENTRY>().0) {
            ssid(dst, n.ssid);
            dst[36] = u8::from(n.hidden) << 2;
            dst[37] = n.minimum.unwrap_or(0).cast_unsigned();
            word(dst, 40, 1); // infrastructure
            word(dst, 48, u32::MAX); // WPA_AUTH_PFN_ANY
        }
        Ok(count)
    }
    /// Encode `pfn_cfg`. Unused slots and flags are zero.
    pub fn frequencies(self, out: &mut [u8]) -> Result<usize> {
        self.validate()?;
        let bytes = out.get_mut(..CONFIG_BYTES).ok_or(Invalid::Command)?;
        bytes.fill(0);
        word(bytes, 4, self.channels.len() as u32);
        for (i, &c) in self.channels.iter().enumerate() {
            half(bytes, 8 + i * 2, self.format.encode(c)?);
        }
        Ok(CONFIG_BYTES)
    }
}
