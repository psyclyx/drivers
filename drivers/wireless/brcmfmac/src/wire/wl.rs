//! The fullmac command, scan and event ABIs.
//! linux: `include/wlioctl_defs.h`, `bcmutils.c` bcm_mkiovar and
//! `wl_cfg80211.c` wldev_mkiovar_bsscfg and wl_cfg80211_connect.
use crate::{Invalid, Result};

pub mod apf;
pub mod art;
pub mod channel;
pub mod event;
pub mod ftm;
pub mod interface;
pub mod mlo;
pub mod nan;
pub mod offload;
pub mod p2p;
pub mod pfn;
pub mod scan;
pub mod security;
pub mod signal;
pub mod twt;
mod xtlv;

/// Parse the firmware's NUL-terminated `cap` list. Truncated words do
/// not establish support.
pub fn capabilities(reply: &[u8]) -> Result<impl Iterator<Item = &[u8]>> {
    let bad = crate::Fault::Response {
        code: code::GET_VAR,
    };
    let end = reply.iter().position(|b| *b == 0).ok_or(bad)?;
    let bytes = &reply[..end];
    if bytes
        .iter()
        .any(|b| !b.is_ascii_graphic() && !b.is_ascii_whitespace())
    {
        return Err(bad.into());
    }
    Ok(bytes
        .split(u8::is_ascii_whitespace)
        .filter(|token| !token.is_empty()))
}

/// Direct command numbers. Additional commands can be issued with
/// [`Request::direct`] without adding a table entry.
pub mod code {
    /// Interface ABI version.
    pub const GET_VERSION: u32 = 1;
    /// Enable MAC.
    pub const UP: u32 = 2;
    /// Disable MAC.
    pub const DOWN: u32 = 3;
    /// Infrastructure mode.
    pub const SET_INFRA: u32 = 20;
    /// 802.11 authentication.
    pub const SET_AUTH: u32 = 22;
    /// Current BSSID.
    pub const GET_BSSID: u32 = 23;
    /// Current SSID.
    pub const GET_SSID: u32 = 25;
    /// Basic association.
    pub const SET_SSID: u32 = 26;
    /// Encryption key.
    pub const SET_KEY: u32 = 45;
    /// Disconnect.
    pub const DISASSOC: u32 = 52;
    /// Roam trigger threshold.
    pub const SET_ROAM_TRIGGER: u32 = 55;
    /// Roam improvement threshold.
    pub const SET_ROAM_DELTA: u32 = 57;
    /// Seconds between periodic roam scans.
    pub const SET_ROAM_SCAN_PERIOD: u32 = 59;
    /// Associated station beacon period in time units.
    pub const GET_BEACON: u32 = 75;
    /// Beacon period in time units.
    pub const SET_BEACON: u32 = 76;
    /// Associated station DTIM interval in beacons.
    pub const GET_DTIM: u32 = 77;
    /// Delivery traffic indication interval.
    pub const SET_DTIM: u32 = 78;
    /// Power management mode.
    pub const SET_PM: u32 = 86;
    /// ASIC and radio revisions.
    pub const GET_REVINFO: u32 = 98;
    /// Enable or disable the active radiotap data path.
    pub const SET_MONITOR: u32 = 108;
    /// AP role control.
    pub const SET_AP: u32 = 118;
    /// Open a station's controlled port after authentication.
    pub const AUTHORIZE: u32 = 121;
    /// Close a station's controlled port.
    pub const DEAUTHORIZE: u32 = 122;
    /// Current signal strength.
    pub const GET_RSSI: u32 = 127;
    /// Authentication and encryption modes.
    pub const SET_WSEC: u32 = 134;
    /// Current association details.
    pub const GET_BSS_INFO: u32 = 136;
    /// Key management.
    pub const SET_WPA_AUTH: u32 = 165;
    /// Query an iovar.
    pub const GET_VAR: u32 = 262;
    /// Update an iovar.
    pub const SET_VAR: u32 = 263;
    /// Supply a master key to the firmware supplicant.
    pub const SET_WSEC_PMK: u32 = 268;
}

#[derive(Clone, Copy)]
enum Scope {
    Bss(u32),
    Link(u8),
}

/// One request with borrowed input. No formatting or logging of
/// payload bytes, which may contain key material.
#[derive(Clone, Copy)]
pub struct Request<'a> {
    /// WLC command code.
    code: u32,
    name: Option<&'a str>,
    index: Option<Scope>,
    input: &'a [u8],
}
impl<'a> Request<'a> {
    /// Direct command and argument bytes.
    pub const fn direct(code: u32, input: &'a [u8]) -> Self {
        Self {
            code,
            name: None,
            index: None,
            input,
        }
    }
    /// Query an iovar, optionally with input parameters.
    pub const fn get(name: &'a str, params: &'a [u8]) -> Self {
        Self {
            code: code::GET_VAR,
            name: Some(name),
            index: None,
            input: params,
        }
    }
    /// Set an iovar.
    pub const fn set(name: &'a str, value: &'a [u8]) -> Self {
        Self {
            code: code::SET_VAR,
            name: Some(name),
            index: None,
            input: value,
        }
    }
    /// Prefix an iovar with `bsscfg:` and include a little-endian
    /// configuration index. Encoding fails for direct commands.
    #[must_use]
    pub const fn indexed(mut self, index: u32) -> Self {
        self.index = Some(Scope::Bss(index));
        self
    }
    /// Select a firmware-local MLO link for a link-specific iovar.
    /// Replaces any prior BSS or link scope. Index 255 is reserved
    /// for an unscoped operation.
    // linux: wldev_common.c wldev_link_mkiovar.
    #[must_use]
    pub const fn on_link(mut self, index: u8) -> Self {
        self.index = Some(Scope::Link(index));
        self
    }
    /// WLC command to post to the control ring.
    pub const fn code(self) -> u32 {
        self.code
    }
    /// Write to the caller's command scratch space. Validation happens
    /// before mutation.
    pub fn encode(self, out: &mut [u8]) -> Result<usize> {
        self.serialize(out.len(), |at, data| {
            out[at..at + data.len()].copy_from_slice(data);
        })
    }
    pub(crate) fn serialize(
        self,
        capacity: usize,
        mut write: impl FnMut(usize, &[u8]),
    ) -> Result<usize> {
        let scope: Option<(&[u8], u32)> = match self.index {
            None => None,
            Some(Scope::Bss(index)) => Some((b"bsscfg:", index)),
            Some(Scope::Link(255)) => return Err(Invalid::Command.into()),
            Some(Scope::Link(index)) => Some((b"link:", index.into())),
        };
        let len = match self.name {
            None if self.index.is_none() => self.input.len(),
            Some(name)
                if !name.is_empty()
                    && name.len() <= 255
                    && name.bytes().all(|b| b.is_ascii_graphic() && b != b':') =>
            {
                self.input.len() + name.len() + 1 + scope.map_or(0, |(prefix, _)| prefix.len() + 4)
            }
            _ => return Err(Invalid::Command.into()),
        };
        if len > capacity || len > usize::from(u16::MAX) {
            return Err(Invalid::Command.into());
        }
        let mut cursor = 0;
        let mut push = |bytes: &[u8]| {
            if !bytes.is_empty() {
                write(cursor, bytes);
                cursor += bytes.len();
            }
        };
        if let Some(name) = self.name {
            if let Some((prefix, _)) = scope {
                push(prefix);
            }
            push(name.as_bytes());
            push(&[0]);
            if let Some((_, index)) = scope {
                push(&index.to_le_bytes());
            }
        }
        push(self.input);
        Ok(len)
    }
}

/// Country specification. Supply a permitted country abbreviation,
/// firmware code and revision from the platform's regulatory policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Country {
    /// ISO abbreviation.
    pub abbreviation: [u8; 2],
    /// Firmware country.
    pub code: [u8; 2],
    /// Firmware revision of this country profile.
    pub revision: i32,
}
impl Country {
    /// Encode `wl_country_t`.
    pub fn encode(self) -> [u8; 12] {
        let mut out = [0; 12];
        out[..2].copy_from_slice(&self.abbreviation);
        out[4..8].copy_from_slice(&self.revision.to_le_bytes());
        out[8..10].copy_from_slice(&self.code);
        out
    }
}

/// Firmware blob type supported by DHD's download handler.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Blob {
    /// Regulatory database.
    Clm,
    /// Platform transmit-power cap profile.
    TxCap,
}
impl Blob {
    /// linux: `dhd_common.c` MAX_CHUNK_LEN.
    pub const CHUNK: usize = 1408;
    /// Scratch bytes for a maximum-sized chunk and aligned header.
    pub const SCRATCH: usize = (Self::CHUNK + 12).next_multiple_of(8);
    /// Name of the corresponding load iovar.
    pub const fn name(self) -> &'static str {
        match self {
            Self::Clm => "clmload",
            Self::TxCap => "txcapload",
        }
    }
    /// Build a single `wl_dload_data_t` including end padding.
    /// The length field covers only unpadded payload bytes.
    /// linux: `dhd_common.c` dhd_download_2_dongle and dhd_download_blob.
    pub fn chunk(self, bytes: &[u8], first: bool, last: bool, out: &mut [u8]) -> Result<usize> {
        // Both txcapload and clmload use DL_TYPE_CLM.
        let dst = Self::download(2, bytes.len(), first, last, out)?;
        dst[12..12 + bytes.len()].copy_from_slice(bytes);
        Ok(dst.len())
    }

    fn download(
        kind: u16,
        size: usize,
        first: bool,
        last: bool,
        out: &mut [u8],
    ) -> Result<&mut [u8]> {
        if size == 0 || size > Self::CHUNK {
            return Err(Invalid::Command.into());
        }
        let len = (12 + size).next_multiple_of(8);
        let dst = out.get_mut(..len).ok_or(Invalid::Command)?;
        dst.fill(0);
        let flags = 0x1000 | (u16::from(first) << 1) | (u16::from(last) << 2);
        dst[..2].copy_from_slice(&flags.to_le_bytes());
        dst[2..4].copy_from_slice(&kind.to_le_bytes());
        dst[4..8].copy_from_slice(&(size as u32).to_le_bytes());
        Ok(dst)
    }
}
