//! Preferred network result events. linux: `wlioctl.h` wl_pfn_scanresults,
//! wl_pfn_scanresult_v3_1 and `wl_cfgscan.c` wl_cfgscan_pfn_handler.
use crate::{
    Invalid, Result,
    wire::wl::{
        channel,
        event::{Event, Kind, Mask},
        scan::Bss,
    },
};
use eth::MacAddr;
use hw::ByteSource;
use wlan::Definition;

impl Kind {
    /// WLC_E_PFN_NET_FOUND.
    pub const PFN_FOUND: Self = Self(33);
    /// WLC_E_PFN_NET_LOST.
    pub const PFN_LOST: Self = Self(34);
    /// WLC_E_PFN_SCAN_COMPLETE.
    pub const PFN_COMPLETE: Self = Self(138);
    /// WLC_E_PFN_PARTIAL_RESULT.
    pub const PFN_PARTIAL: Self = Self(202);
}
impl Mask {
    /// Additional events for scheduled discovery. Subscribe before
    /// enabling PFN and keep event buffers posted across wake.
    pub fn preferred() -> Self {
        let mut mask = Self::EMPTY;
        for event in [
            Kind::PFN_FOUND,
            Kind::PFN_LOST,
            Kind::PFN_PARTIAL,
            Kind::PFN_COMPLETE,
        ] {
            mask.0[event.0 as usize / 8] |= 1 << (event.0 % 8);
        }
        mask
    }
}
/// Channel identity in a preferred network result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Location {
    /// A legacy channel number with no band.
    Number(u8),
    /// A chanspec including the band.
    Channel(Definition),
}
/// Checked preferred network information.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Match<'a> {
    /// Reported BSSID.
    pub bssid: MacAddr,
    /// The advertised SSID bytes or a four-byte short SSID if flags
    /// bit zero is set. Empty when only an index was returned.
    pub ssid: &'a [u8],
    /// Index union when no name was returned, on revisions 2 and 3.
    pub index: Option<u16>,
    /// Chanspec or channel number.
    pub location: Location,
    /// Subnet flags from v3.
    pub flags: u16,
    /// Signal strength in dBm.
    pub rssi: i16,
    /// Age in seconds.
    pub age: u16,
}
impl<'a> Match<'a> {
    fn decode(info: &'a [u8], revision: u16) -> Result<Self> {
        let (location, n, flags, at) = if revision == 3 {
            (
                Location::Channel(channel::decode(info.u16_at(6))?),
                info[8],
                info.u16_at(10),
                12,
            )
        } else {
            (Location::Number(info[6]), info[7], 0, 8)
        };
        if n > 32 || flags & 1 != 0 && n != 4 {
            return Err(Invalid::Event.into());
        }
        Ok(Self {
            bssid: MacAddr(info.array_at(0)),
            location,
            flags,
            ssid: &info[at..at + usize::from(n)],
            index: (n == 0 && revision != 1).then(|| info.u16_at(at)),
            rssi: info.u16_at(at + 32).cast_signed(),
            age: info.u16_at(at + 34),
        })
    }
}
fn width(revision: u16) -> usize {
    if revision == 3 { 48 } else { 44 }
}
/// A complete, prevalidated batch of network records.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Matches<'a> {
    /// True when no more records follow this batch.
    pub complete: bool,
    /// Scan-mode flags on v4/v5.
    pub flags: u16,
    /// Optional scan bucket on v2 and later.
    pub bucket: Option<u32>,
    revision: u16,
    bytes: &'a [u8],
}
impl<'a> Matches<'a> {
    /// Validate revisions 1 through 5, including every record's fields,
    /// before making any record available.
    pub fn parse(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() < 12 {
            return Err(Invalid::Event.into());
        }
        let version = bytes.u16_at(0);
        let revision = match version {
            1..=3 => version,
            4 => 2,
            5 => 3,
            _ => return Err(Invalid::Event.into()),
        };
        let declared = usize::from(bytes.u16_at(2));
        let status = bytes.u16_at(4);
        let flags = bytes.u16_at(6);
        if declared != if version == 5 { bytes.len() } else { 0 }
            || status > 1
            || (version < 4 && flags != 0)
        {
            return Err(Invalid::Event.into());
        }
        let at = if version == 1 { 12 } else { 16 };
        let payload = bytes.get(at..).ok_or(Invalid::Event)?;
        let n = width(revision);
        if !payload.len().is_multiple_of(n) || payload.len() / n != bytes.u32_at(8) as usize {
            return Err(Invalid::Event.into());
        }
        for record in payload.chunks_exact(n) {
            Match::decode(record, revision)?;
        }
        Ok(Self {
            complete: status == 1,
            flags,
            bucket: (version != 1).then(|| bytes.u32_at(12)),
            revision,
            bytes: payload,
        })
    }
}
impl<'a> Iterator for Matches<'a> {
    type Item = Match<'a>;
    fn next(&mut self) -> Option<Self::Item> {
        let (part, rest) = self.bytes.split_at_checked(width(self.revision))?;
        self.bytes = rest;
        Match::decode(part, self.revision).ok()
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        let n = self.bytes.len() / width(self.revision);
        (n, Some(n))
    }
}
impl ExactSizeIterator for Matches<'_> {}
impl core::iter::FusedIterator for Matches<'_> {}
/// PFN reports, independent of ordinary extended scan synchronization IDs.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Notice<'a> {
    /// Newly observed networks.
    Found(Matches<'a>),
    /// Aged-out networks.
    Lost(Matches<'a>),
    /// Full scan result with a length-checked BSS and information elements.
    Partial {
        /// PFN summary.
        network: Match<'a>,
        /// Detailed scan record.
        bss: Bss<'a>,
    },
    /// End of one scan cycle. The host can explicitly stop discovery.
    Complete {
        /// WLC_E_STATUS, zero for success.
        status: u32,
        /// Firmware-specific reason.
        reason: u32,
    },
}
impl<'a> Event<'a> {
    /// Parse an event for a scheduled scan. Check the interface, BSS
    /// and firmware generation before dispatching a report.
    pub fn preferred(self) -> Result<Notice<'a>> {
        let data = self.data;
        match self.kind {
            Kind::PFN_FOUND => Ok(Notice::Found(Matches::parse(data)?)),
            Kind::PFN_LOST => Ok(Notice::Lost(Matches::parse(data)?)),
            Kind::PFN_COMPLETE => Ok(Notice::Complete {
                status: self.status,
                reason: self.reason,
            }),
            Kind::PFN_PARTIAL
                if data.len() >= 12 && (1..=3).contains(&data.u32_at(0)) && data.u32_at(8) == 1 =>
            {
                let revision = data.u16_at(0);
                let (network, record) = data[12..]
                    .split_at_checked(width(revision))
                    .ok_or(Invalid::Event)?;
                let network = Match::decode(network, revision)?;
                let bss = Bss::parse(record)?;
                Ok(Notice::Partial { network, bss })
            }
            _ => Err(Invalid::Event.into()),
        }
    }
}
