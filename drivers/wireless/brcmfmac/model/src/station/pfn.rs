//! PFN table, command ordering, threshold evaluation and full results.
use super::{AccessPoint, Reply, Station};
use hw::ByteSource;

/// Firmware timing query support.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PfnVersion {
    /// Reject the query with BCME_UNSUPPORTED, accept the old setter.
    Legacy,
    /// Version 2 with a query.
    V2,
    /// Version 3 with the length field.
    V3,
}
#[derive(Debug)]
struct Filter {
    ssid: Vec<u8>,
    rssi: i8,
    hidden: bool,
}
/// Optional PFN engine. Invoke [`Station::scan_preferred`] to simulate
/// one firmware scan after changing the visible network list.
pub struct Preferred {
    /// Supported parameter format.
    pub version: PfnVersion,
    /// APs which answer only directed SSID probes.
    pub hidden: Vec<[u8; 6]>,
    owner: Option<u8>,
    timing: Option<(u32, u8, u8)>,
    filters: Vec<Filter>,
    channels: Option<Vec<u16>>,
    active: bool,
}
impl Preferred {
    /// Disabled and unconfigured.
    pub const fn new(version: PfnVersion) -> Self {
        Self {
            version,
            hidden: Vec::new(),
            owner: None,
            timing: None,
            filters: Vec::new(),
            channels: None,
            active: false,
        }
    }
    /// Enabled for scheduled discovery.
    pub const fn active(&self) -> bool {
        self.active
    }
    /// Configured interval, repeat count and exponent.
    pub const fn timing(&self) -> Option<(u32, u8, u8)> {
        self.timing
    }
    /// Channel numbers or chanspecs retained by firmware.
    pub fn channels(&self) -> Option<&[u16]> {
        self.channels.as_deref()
    }
    pub(crate) fn reset(&mut self) {
        self.owner = None;
        self.timing = None;
        self.filters.clear();
        self.channels = None;
        self.active = false;
    }
    fn template(&self) -> Vec<u8> {
        let mut bytes = vec![0; 24];
        if self.version == PfnVersion::V3 {
            bytes.resize(28, 0);
            bytes[..4].copy_from_slice(&[3, 0, 28, 0]);
        } else {
            bytes[0] = 2;
        }
        bytes
    }
    pub(super) fn command(&mut self, interface: u8, set: bool, name: &str, bytes: &[u8]) -> Reply {
        if name == "pfn_set" && !set {
            if self.version == PfnVersion::Legacy {
                return Err(-23);
            }
            if bytes != [0; 28] {
                return Err(-2);
            }
            return Ok(self.template());
        }
        if !set {
            return Err(-23);
        }
        if name == "pfn" && bytes == [0; 4] {
            self.active = false;
            self.owner = Some(interface);
            return Ok(vec![]);
        }
        if self.active || self.owner != Some(interface) {
            return Err(-16);
        }
        match name {
            "pfnclear" if bytes.is_empty() => {
                self.reset();
                self.owner = Some(interface);
            }
            "pfn_set" => {
                let layout = self.template();
                if bytes.len() != layout.len()
                    || bytes[..4] != layout[..4]
                    || !matches!(bytes.u32_at(4), 1..=0x7fff_ffff)
                    || bytes.u32_at(8) != 0
                    || bytes[14..18] != [0; 4]
                    || bytes[20..].iter().any(|v| *v != 0)
                    || bytes.u16_at(12) != if bytes[19] == 0 { 0x1808 } else { 0x1848 }
                {
                    return Err(-2);
                }
                self.timing = Some((bytes.u32_at(4), bytes[18], bytes[19]));
            }
            "pfn_add" if self.timing.is_some() && self.filters.is_empty() => {
                let (items, pad) = bytes.as_chunks::<56>();
                if !(1..=16).contains(&items.len()) || !pad.is_empty() {
                    return Err(-2);
                }
                let mut filters = vec![];
                for item in items {
                    let n = item.u32_at(0) as usize;
                    if !(1..=32).contains(&n)
                        || item[4 + n..36].iter().any(|v| *v != 0)
                        || !matches!(item[36], 0 | 4)
                        || item.u16_at(38) != 0
                        || item.u32_at(40) != 1
                        || item.u32_at(44) != 0
                        || item.u32_at(48) != u32::MAX
                        || item.u32_at(52) != 0
                    {
                        return Err(-2);
                    }
                    filters.push(Filter {
                        ssid: item[4..4 + n].to_vec(),
                        hidden: item[36] != 0,
                        rssi: item[37].cast_signed(),
                    });
                }
                self.filters = filters;
            }
            "pfn_cfg" if !self.filters.is_empty() && bytes.len() == 140 => {
                let n = bytes.u32_at(4) as usize;
                if n > 64 || bytes.u32_at(0) != 0 || bytes[8 + n * 2..].iter().any(|v| *v != 0) {
                    return Err(-2);
                }
                self.channels = Some((0..n).map(|i| bytes.u16_at(8 + i * 2)).collect());
            }
            "pfn" if bytes == [1, 0, 0, 0] && self.channels.is_some() => self.active = true,
            _ => return Err(-2),
        }
        Ok(vec![])
    }
    fn matches(&self, ap: &AccessPoint) -> bool {
        let Some(channels) = self.channels.as_ref() else {
            return false;
        };
        if !channels.is_empty()
            && !channels.contains(&ap.channel)
            && !channels.contains(&(ap.channel & 0xff))
        {
            return false;
        }
        self.filters.iter().any(|f| {
            f.ssid == ap.ssid
                && (f.rssi == 0 || ap.rssi >= i16::from(f.rssi))
                && (f.hidden || !self.hidden.contains(&ap.peer))
        })
    }
}

impl Station {
    /// Queue one full result per matching AP and a completion. Follow
    /// with `BrcmfmacModel::work` to deliver to posted event buffers.
    pub fn scan_preferred(&mut self, status: u32) -> Option<usize> {
        let engine = self.preferred.as_ref().filter(|p| p.active)?;
        let interface = engine.owner?;
        let matches: Vec<_> = self
            .networks
            .iter()
            .filter(|ap| engine.matches(ap))
            .cloned()
            .collect();
        for ap in &matches {
            let mut result = vec![0; 60];
            result[0] = 3;
            result[8] = 1;
            result[12..18].copy_from_slice(&ap.peer);
            result[18..20].copy_from_slice(&ap.channel.to_le_bytes());
            result[20] = ap.ssid.len() as u8;
            result[24..24 + ap.ssid.len()].copy_from_slice(&ap.ssid);
            result[56..58].copy_from_slice(&ap.rssi.to_le_bytes());
            result.extend_from_slice(&ap.bss());
            self.emit(interface, 202, 8, 0, ap.peer, &result);
        }
        self.emit(interface, 138, status, 0, [0; 6], &[]);
        Some(matches.len())
    }
}
