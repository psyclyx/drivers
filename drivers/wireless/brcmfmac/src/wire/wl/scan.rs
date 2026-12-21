//! Extended scans, association parameters and BSS records.
//! linux: `include/wlioctl.h`, `wl_cfgscan.c` wl_run_escan,
//! wl_scan_prep and `wl_cfg80211.c` wl_fillup_assoc_params.
mod address;
use super::channel;
use crate::{Invalid, Result};
pub use address::{Address, Scans};
use eth::MacAddr;
use hw::ByteSource;
use wlan::{Definition, Elements, Width};

pub(super) fn word(out: &mut [u8], at: usize, v: u32) {
    out[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
pub(super) fn half(out: &mut [u8], at: usize, v: u16) {
    out[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
pub(super) fn ssid(out: &mut [u8], name: &[u8]) {
    word(out, 0, name.len() as u32);
    out[4..4 + name.len()].copy_from_slice(name);
}
fn channels(out: &mut [u8], values: &[Definition]) -> Result<()> {
    for (i, &c) in values.iter().enumerate() {
        half(out, i * 2, channel::encode(c)?);
    }
    Ok(())
}

/// Dwell times in milliseconds. Each `-1` requests a firmware default.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dwell {
    /// Probes per channel.
    pub probes: i32,
    /// Active scan dwell time.
    pub active: i32,
    /// Passive scan dwell time.
    pub passive: i32,
    /// Associated home channel dwell time.
    pub home: i32,
}
impl Dwell {
    /// Firmware-selected dwell times.
    pub const FIRMWARE: Self = Self {
        probes: -1,
        active: -1,
        passive: -1,
        home: -1,
    };
    /// DHD dwell times for joining with an explicit channel list.
    pub const fn join(targeted: bool) -> Self {
        let active = if targeted { 320 } else { 80 };
        Self {
            probes: active / 20,
            active,
            passive: 400,
            home: -1,
        }
    }
    fn encode(self, out: &mut [u8]) -> Result<()> {
        for (i, time) in [self.probes, self.active, self.passive, self.home]
            .into_iter()
            .enumerate()
        {
            if time < -1 {
                return Err(Invalid::Command.into());
            }
            word(out, i * 4, time.cast_unsigned());
        }
        Ok(())
    }
}

/// Scan command action code.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u16)]
pub enum Action {
    /// Start a new extended scan.
    Start = 1,
    /// Request more results.
    Continue = 2,
    /// Cancel the matching scan.
    Abort = 3,
}

/// One `escan` request. Select channels allowed by the platform.
/// An empty list defers the choice to configured firmware policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Scan<'a> {
    /// Interface version from `scan_ver`, 1 through 4.
    pub version: u16,
    /// Sync ID for matching subsequent events.
    pub sync: u16,
    /// Requested action.
    pub action: Action,
    /// Dwell times.
    pub dwell: Dwell,
    /// Suppress active probes.
    pub passive: bool,
    /// Include reduced neighbor report channels (v3 or v4).
    pub neighbors: bool,
    /// Twenty MHz channels.
    pub channels: &'a [Definition],
    /// Directed and wildcard SSIDs (up to 32 octets each).
    pub ssids: &'a [&'a [u8]],
}
impl Scan<'_> {
    /// Build header, channels, alignment padding and the counted SSID
    /// list. Return the encoded length.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        self.encode_inner(out, None)
    }

    // linux: wl_cfgp2p_escan carries its sole SSID in the fixed header.
    // It ends immediately after the channel list, even for odd counts.
    pub(super) fn encode_inner(self, out: &mut [u8], inline: Option<&[u8]>) -> Result<usize> {
        let fixed = match self.version {
            1 => 64,
            2 | 3 => 72,
            4 => 80,
            _ => return Err(Invalid::Command.into()),
        };
        if inline.is_some_and(|name| name.len() > 32 || !self.ssids.is_empty())
            || (self.neighbors && self.version < 3)
            || self.ssids.len() > usize::from(u16::MAX)
            || self.channels.len() > usize::from(u16::MAX)
            || self.ssids.iter().any(|s| s.len() > 32)
            || self.channels.iter().any(|c| c.width() != Width::Mhz20)
        {
            return Err(Invalid::Command.into());
        }
        let list = 2 * self.channels.len();
        let tail = fixed
            + if inline.is_some() {
                list
            } else {
                list.next_multiple_of(4)
            };
        let len = 8 + tail + self.ssids.len() * 36;
        if len > usize::from(u16::MAX) {
            return Err(Invalid::Command.into());
        }
        let out = out.get_mut(..len).ok_or(Invalid::Command)?;
        out.fill(0);
        word(out, 0, self.version.into());
        half(out, 4, self.action as u16);
        half(out, 6, self.sync);
        let p = &mut out[8..];
        let start = if self.version == 1 {
            p[43] = u8::from(self.passive);
            0
        } else {
            half(p, 0, self.version);
            half(p, 2, fixed as u16);
            p[47] = u8::from(self.neighbors) << 1;
            word(p, 48, u32::from(self.passive));
            4
        };
        if let Some(name) = inline {
            ssid(&mut p[start..], name);
        }
        p[start + 36..start + 42].fill(0xff);
        p[start + 42] = 2;
        let dwell = match self.version {
            1 => 44,
            4 => 56,
            _ => 52,
        };
        self.dwell.encode(&mut p[dwell..])?;
        word(
            p,
            fixed - 4,
            ((self.ssids.len() as u32) << 16) | self.channels.len() as u32,
        );
        channels(&mut p[fixed..], self.channels)?;
        for (slot, name) in p[tail..].as_chunks_mut::<36>().0.iter_mut().zip(self.ssids) {
            ssid(slot, name);
        }
        Ok(len)
    }
}

/// Optional BSSID preference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// Let firmware choose.
    Any,
    /// Limit association to a single BSSID.
    Only(MacAddr),
    /// Prefer this BSSID (v1 and up).
    Prefer(MacAddr),
}
/// One association request for the `join` iovar.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Join<'a> {
    /// Interface version from `join_ver`, 0 through 3.
    pub version: u16,
    /// Network name.
    pub ssid: &'a [u8],
    /// Target preference.
    pub target: Target,
    /// Optional MLD address for v3.
    pub mld: Option<MacAddr>,
    /// Firmware scan parameters.
    pub dwell: Dwell,
    /// Candidate channels.
    pub channels: &'a [Definition],
}
impl Join<'_> {
    /// Build extended join parameters including the revision-specific
    /// association structure. Use firmware scoring for v2 multi-link.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        let fixed = match self.version {
            0 => 68,
            1 => 76,
            2 => 80,
            3 => 84,
            _ => return Err(Invalid::Command.into()),
        };
        if self.ssid.is_empty()
            || self.ssid.len() > 32
            || self.channels.len() > (usize::from(u16::MAX) - fixed) / 2
            || self.mld.is_some_and(|m| self.version != 3 || !m.is_valid())
        {
            return Err(Invalid::Command.into());
        }
        let bssid = match self.target {
            Target::Any => MacAddr::BROADCAST,
            Target::Only(a) if a.is_valid() => a,
            Target::Prefer(a) if self.version != 0 && a.is_valid() => a,
            _ => return Err(Invalid::Command.into()),
        };
        let len = fixed + 2 * self.channels.len();
        let out = out.get_mut(..len).ok_or(Invalid::Command)?;
        out.fill(0);
        let (start, peer) = if self.version == 0 {
            (0, 56)
        } else {
            half(out, 0, self.version);
            half(out, 60, self.version);
            half(out, 62, u16::from(matches!(self.target, Target::Prefer(_))));
            (4, 64)
        };
        ssid(&mut out[start..], self.ssid);
        self.dwell.encode(&mut out[start + 40..])?;
        out[peer..peer + 6].copy_from_slice(&bssid.0);
        if let Some(mld) = self.mld {
            out[72..78].copy_from_slice(&mld.0);
        }
        word(out, fixed - 4, self.channels.len() as u32);
        channels(&mut out[fixed..], self.channels)?;
        Ok(len)
    }
}

/// Decoded BSS information. Newer revisions add fields ahead of the
/// IE block, whose offset is explicitly encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Bss<'a> {
    /// Firmware record version.
    pub version: u32,
    /// BSSID of the AP.
    pub bssid: MacAddr,
    /// Beacon interval in TUs.
    pub period: u16,
    /// Beacon capability flags.
    pub capability: u16,
    /// Network name (empty if hidden).
    pub ssid: &'a [u8],
    /// Channel geometry.
    pub channel: Definition,
    /// DTIM interval in beacons.
    pub dtim: u8,
    /// Signal strength in dBm.
    pub rssi: i16,
    /// PHY noise level in dBm.
    pub noise: i8,
    /// Signal-to-noise ratio.
    pub snr: i16,
    /// Checked information elements including IE headers.
    pub ies: &'a [u8],
}
impl<'a> Bss<'a> {
    /// Read exactly one length-delimited record.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 126
            || bytes.u32_at(4) as usize != bytes.len()
            || bytes[18] > 32
            || !matches!(bytes.u32_at(0), 109 | 112 | 114..=116)
        {
            return Err(Invalid::Event.into());
        }
        let offset = usize::from(bytes.u16_at(116));
        let len = bytes.u32_at(120) as usize;
        if offset < 126 {
            return Err(Invalid::Event.into());
        }
        let ies = bytes
            .get(offset..)
            .and_then(|data| data.get(..len))
            .ok_or(Invalid::Event)?;
        Elements::new(ies).validate().map_err(|_| Invalid::Event)?;
        Ok(Self {
            version: bytes.u32_at(0),
            bssid: MacAddr(bytes.array_at(8)),
            period: bytes.u16_at(14),
            capability: bytes.u16_at(16),
            ssid: &bytes[19..19 + usize::from(bytes[18])],
            channel: channel::decode(bytes.u16_at(72))?,
            dtim: bytes[76],
            rssi: bytes.u16_at(78).cast_signed(),
            noise: bytes[80].cast_signed(),
            snr: bytes.u16_at(124).cast_signed(),
            ies,
        })
    }
}

/// Matching scan result records, validated before iteration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Results<'a> {
    /// Scan synchronization ID.
    pub sync: u16,
    /// Record list version.
    pub version: u32,
    count: u16,
    remaining: &'a [u8],
}
impl<'a> Results<'a> {
    /// Read a `wl_escan_result` and validate all embedded records.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 12 || bytes.u32_at(0) as usize != bytes.len() {
            return Err(Invalid::Event.into());
        }
        let result = Self {
            version: bytes.u32_at(4),
            sync: bytes.u16_at(8),
            count: bytes.u16_at(10),
            remaining: &bytes[12..],
        };
        let mut check = result.clone();
        while check.count > 0 {
            check.next().ok_or(Invalid::Event)?;
        }
        if !check.remaining.is_empty() {
            return Err(Invalid::Event.into());
        }
        Ok(result)
    }
}
impl<'a> Iterator for Results<'a> {
    type Item = Bss<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        if self.count == 0 || self.remaining.len() < 8 {
            return None;
        }
        let (record, rest) = self
            .remaining
            .split_at_checked(self.remaining.u32_at(4) as usize)?;
        let bss = Bss::parse(record).ok()?;
        self.count -= 1;
        self.remaining = rest;
        Some(bss)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = usize::from(self.count);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Results<'_> {}
