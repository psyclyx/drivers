//! Optional radio facade for testing the command path. This model
//! interprets bytes rather than using the driver's encoders to respond.
mod apf;
mod ftm;
mod mlo;
mod nan;
mod p2p;
mod signal;
mod twt;
pub use apf::PacketFilter;
pub use ftm::{FineTiming, TimingFormat};
pub use nan::Nan;
pub use p2p::{Actions, Direct, DirectGroup, Transmission};
pub use signal::Signal;
pub use twt::{TargetWake, WakeSession};
mod pfn;
use hw::ByteSource;
pub use mlo::{AccessLink, MultiLink};
pub use pfn::{PfnVersion, Preferred};
use std::collections::{BTreeMap, VecDeque};

/// One synthetic access point in a test environment.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct AccessPoint {
    /// Network name, up to 32 octets.
    pub ssid: Vec<u8>,
    /// BSSID.
    pub peer: [u8; 6],
    /// Raw 16-bit chanspec.
    pub channel: u16,
    /// RSSI in dBm.
    pub rssi: i16,
    /// Additional information elements following the SSID.
    pub extra: Vec<u8>,
}
impl AccessPoint {
    const PERIOD: u8 = 100;
    const DTIM: u8 = 2;
    fn bss(&self) -> Vec<u8> {
        assert!(self.ssid.len() <= 32);
        let len = 184 + 2 + self.ssid.len() + self.extra.len();
        let mut out = vec![0; len];
        out[0] = 115;
        out[4..8].copy_from_slice(&(len as u32).to_le_bytes());
        out[8..14].copy_from_slice(&self.peer);
        out[14] = Self::PERIOD;
        out[16] = 1;
        out[18] = self.ssid.len() as u8;
        out[19..19 + self.ssid.len()].copy_from_slice(&self.ssid);
        out[72..74].copy_from_slice(&self.channel.to_le_bytes());
        out[76] = Self::DTIM;
        out[78..80].copy_from_slice(&self.rssi.to_le_bytes());
        out[80] = (-95i8).cast_unsigned();
        out[116] = 184;
        out[120..124].copy_from_slice(&((len - 184) as u32).to_le_bytes());
        out[124..126].copy_from_slice(&self.rssi.saturating_add(95).to_le_bytes());
        out[185] = self.ssid.len() as u8;
        out[186..186 + self.ssid.len()].copy_from_slice(&self.ssid);
        out[186 + self.ssid.len()..].copy_from_slice(&self.extra);
        out
    }
}

/// Firmware state of one virtual ART interface.
#[derive(Default, Debug, Clone, Copy)]
pub struct Art {
    /// Virtual interface number.
    pub interface: u8,
    /// Assigned address.
    pub mac: [u8; 6],
    /// Configured radio channel.
    pub channel: u16,
    /// Installed BSSID filter.
    pub bssid: [u8; 6],
    /// Adaptive preamble ceiling.
    pub maximum: Option<u8>,
    /// Fixed ratespec.
    pub ratespec: Option<u32>,
    /// Data transmit enable.
    pub enable: bool,
    /// MAC receive enable.
    pub monitor: bool,
}

impl Art {
    fn configure(&mut self, name: &str, bytes: &[u8]) -> Reply {
        match name {
            "chanspec" if bytes.len() == 4 && !self.monitor => self.channel = bytes.u16_at(0),
            "art" if bytes.len() >= 8 => match (bytes[0], bytes.len()) {
                (2, 16)
                    if self.channel != 0
                        && bytes[..8] == [2, 0, 12, 0, 1, 0, 0, 0]
                        && bytes[14..] == [0, 0] =>
                {
                    self.bssid = bytes.array_at(8);
                }
                (3, 8)
                    if bytes[..4] == [3, 0, 1, 0]
                        && (1..=3).contains(&bytes[4])
                        && self.ratespec.is_none() =>
                {
                    self.maximum = Some(bytes[4]);
                }
                (1, 8) if self.bssid != [0; 6] && bytes[..4] == [1, 0, 1, 0] => {
                    self.enable = bytes[4] != 0;
                }
                _ => return Err(-2),
            },
            "2g_rate" | "5g_rate" if bytes.len() == 4 && self.monitor && self.maximum.is_none() => {
                if (self.channel >> 14 == 3) != (name == "5g_rate") {
                    return Err(-2);
                }
                self.ratespec = Some(bytes.u32_at(0));
            }
            _ => return Err(-2),
        }
        Ok(vec![])
    }
}

/// Minimal fullmac station. Treats the supplied APs as reachable and
/// handles exact SSID, channel and BSSID filtering. No RF or encryption.
pub struct Station {
    /// Current station MAC.
    pub mac: [u8; 6],
    /// WLC interface major and minor, independent of ioctl revision.
    pub wlc_version: [u16; 2],
    /// Networks visible to this station.
    pub networks: Vec<AccessPoint>,
    /// Current association.
    pub joined: Option<AccessPoint>,
    secondary: BTreeMap<u8, Option<AccessPoint>>,
    signals: BTreeMap<u8, Signal>,
    /// Raw iovar content by BSS index and name.
    pub values: BTreeMap<(u32, String), Vec<u8>>,
    /// Secondary interface, BSS number and role.
    pub interfaces: BTreeMap<u8, (u8, u8)>,
    /// Virtual radio configuration, while created.
    pub art: Option<Art>,
    /// Optional firmware-managed multi-link association.
    pub multi_link: Option<MultiLink>,
    /// Firmware target wake time service.
    pub twt: Option<TargetWake>,
    /// Optional PROXD timing engine.
    pub timing: Option<FineTiming>,
    /// Optional Wi-Fi Direct discovery and group state.
    pub direct: Option<Direct>,
    /// Optional Wi-Fi Aware firmware peer.
    pub nan: Option<Nan>,
    /// Optional scheduled preferred-network scan engine.
    pub preferred: Option<Preferred>,
    /// Optional packet-filter firmware. Add `apf` to the `cap` iovar
    /// separately to emulate supported or inconsistent advertisement.
    pub packet_filter: Option<PacketFilter>,
    /// Active scan address configuration. The tuple holds base,
    /// firmware random mask and scan bitmap.
    pub scan_address: Option<([u8; 6], [u8; 6], u16)>,
    /// Retain pending events for a late-event test.
    pub hold_interface: bool,
    /// Put IF notifications ahead of the create/remove replies.
    pub early_interface: bool,
    /// Reject one indexed command counting from zero, then clear.
    pub reject: Option<(usize, i16)>,
    /// Regulatory blob collected over one or more chunks.
    pub clm: Vec<u8>,
    /// Transmit cap blob collected over one or more chunks.
    pub txcap: Vec<u8>,
    /// MAC enabled.
    pub up: bool,
    mask: [u8; 28],
    pub(super) pending: VecDeque<(u8, Vec<u8>)>,
}

type Reply = Result<Vec<u8>, i16>;

impl Station {
    /// Start a synthetic fullmac radio with the requested station MAC.
    pub fn new(mac: [u8; 6], networks: Vec<AccessPoint>) -> Self {
        Self {
            mac,
            wlc_version: [16, 1],
            networks,
            joined: None,
            secondary: BTreeMap::new(),
            signals: BTreeMap::new(),
            values: BTreeMap::new(),
            interfaces: BTreeMap::new(),
            art: None,
            multi_link: None,
            direct: None,
            twt: None,
            timing: None,
            nan: None,
            preferred: None,
            packet_filter: None,
            scan_address: None,
            hold_interface: false,
            early_interface: false,
            reject: None,
            clm: vec![],
            txcap: vec![],
            up: false,
            mask: [0; 28],
            pending: VecDeque::new(),
        }
    }

    // Every boot starts without active links or interface numbers.
    // Keep the synthetic peer topology and configured capabilities.
    pub(super) fn retire(&mut self) {
        self.pending.clear();
        self.mask.fill(0);
        self.clear_nan();
        if let Some(engine) = self.timing.as_mut() {
            engine.reset();
        }
        self.clear_direct();
        if let Some(engine) = self.twt.as_mut() {
            engine.reset();
        }
        self.art = None;
        self.interfaces.clear();
        self.joined = None;
        self.secondary.clear();
        self.signals.clear();
        self.up = false;
        self.scan_address = None;
        self.values.retain(|(b, name), _| *b == 0 && name == "cap");
        self.clm.clear();
        self.txcap.clear();
        if let Some(links) = self.multi_link.as_mut() {
            links.reset();
        }
        if let Some(filter) = self.packet_filter.as_mut() {
            filter.reset();
        }
        if let Some(engine) = self.preferred.as_mut() {
            engine.reset();
        }
    }

    fn emit(
        &mut self,
        interface: u8,
        event: u8,
        status: u32,
        flags: u16,
        peer: [u8; 6],
        data: &[u8],
    ) {
        self.emit_status(interface, event, (status, 0), flags, peer, data);
    }

    fn emit_status(
        &mut self,
        interface: u8,
        event: u8,
        (status, reason): (u32, u32),
        flags: u16,
        peer: [u8; 6],
        data: &[u8],
    ) {
        self.emit_at(
            (
                interface,
                self.interfaces.get(&interface).map_or(0, |x| x.0),
            ),
            event,
            (status, reason),
            flags,
            peer,
            data,
        );
    }

    fn emit_at(
        &mut self,
        (interface, bss): (u8, u8),
        event: u8,
        (status, reason): (u32, u32),
        flags: u16,
        peer: [u8; 6],
        data: &[u8],
    ) {
        if self.mask[usize::from(event / 8)] & (1 << (event % 8)) == 0 {
            return;
        }
        let size = 74 + data.len();
        assert!(u16::try_from(size).is_ok());
        let mut bytes = vec![0; size];
        bytes[..6].copy_from_slice(&self.mac);
        bytes[6..12].copy_from_slice(&peer);
        bytes[12..16].copy_from_slice(&[0x88, 0x6c, 0x80, 1]);
        bytes[16..18].copy_from_slice(&((size - 18) as u16).to_be_bytes());
        bytes[18..26].copy_from_slice(&[0, 0, 0x10, 0x18, 0, 1, 0, 2]);
        bytes[26..28].copy_from_slice(&flags.to_be_bytes());
        bytes[31] = event;
        bytes[32..36].copy_from_slice(&status.to_be_bytes());
        bytes[36..40].copy_from_slice(&reason.to_be_bytes());
        bytes[44..48].copy_from_slice(&(data.len() as u32).to_be_bytes());
        bytes[48..54].copy_from_slice(&peer);
        bytes[54..58].copy_from_slice(b"wlan");
        bytes[70] = interface;
        bytes[71] = bss;
        bytes[72..72 + data.len()].copy_from_slice(data);
        self.pending.push_back((interface, bytes));
    }

    fn scan(&mut self, interface: u8, bytes: &[u8], discovery: Option<(u8, u8)>) -> Reply {
        if !self.up || bytes.len() < 72 {
            return Err(-2);
        }
        let major = bytes.u32_at(0);
        let first = match major {
            1 => 72,
            2 | 3 => 80,
            4 => 88,
            _ => return Err(-2),
        };
        if bytes.len() < first
            || major > 1
                && (u32::from(bytes.u16_at(8)) != major
                    || usize::from(bytes.u16_at(10)) != first - 8)
        {
            return Err(-2);
        }
        let action = bytes.u16_at(4);
        let count = usize::from(bytes.u16_at(first - 4));
        let tail = first
            + if discovery.is_some() {
                count * 2
            } else {
                (count * 2).next_multiple_of(4)
            };
        let names = usize::from(bytes.u16_at(first - 2));
        if bytes.len() != tail + names * 36 {
            return Err(-2);
        }
        let target = if let Some((bss, phase)) = discovery {
            let at = if major == 1 { 8 } else { 12 };
            let wildcard: &[u8] = match phase {
                0 => b"DIRECT-",
                2 => b"",
                _ => return Err(-2),
            };
            if names != 0
                || bytes.u32_at(at) as usize != wildcard.len()
                || &bytes[at + 4..at + 4 + wildcard.len()] != wildcard
            {
                return Err(-2);
            }
            (interface, bss)
        } else {
            (
                interface,
                self.interfaces.get(&interface).map_or(0, |x| x.0),
            )
        };
        let mut result = vec![0; 12];
        result[4] = 2;
        result[8..10].copy_from_slice(&bytes[6..8]);
        if action != 3 {
            for ap in &self.networks {
                if discovery.is_some() && !ap.ssid.starts_with(b"DIRECT-") {
                    continue;
                }
                if count != 0 && !(0..count).any(|i| bytes.u16_at(first + 2 * i) == ap.channel) {
                    continue;
                }
                if names != 0
                    && !(0..names).any(|i| {
                        let at = tail + 36 * i;
                        let n = bytes.u32_at(at) as usize;
                        n == 0 || n <= 32 && bytes[at + 4..at + 4 + n] == ap.ssid
                    })
                {
                    continue;
                }
                let n = result.u16_at(10).checked_add(1).ok_or(-2i16)?;
                result[10..12].copy_from_slice(&n.to_le_bytes());
                result.extend(ap.bss());
            }
        }
        if result.len() > 12 {
            let len = (result.len() as u32).to_le_bytes();
            result[..4].copy_from_slice(&len);
            self.emit_at(target, 69, (8, 0), 0, [0; 6], &result);
        }
        result.truncate(12);
        result[..4].copy_from_slice(&12u32.to_le_bytes());
        result[10..12].fill(0);
        self.emit_at(
            target,
            69,
            (if action == 3 { 4 } else { 0 }, 0),
            0,
            [0; 6],
            &result,
        );
        Ok(vec![])
    }

    fn join(&mut self, interface: u8, bytes: &[u8]) -> Reply {
        if !self.up || bytes.len() < 68 {
            return Err(-2);
        }
        let (start, peer, fixed) = match bytes.u16_at(0) {
            1 if bytes.len() >= 76 && bytes.u16_at(60) == 1 => (4, 64, 76),
            2 if bytes.len() >= 80 && bytes.u16_at(60) == 2 => (4, 64, 80),
            3 if bytes.len() >= 84 && bytes.u16_at(60) == 3 => (4, 64, 84),
            _ => (0, 56, 68),
        };
        let count = bytes.u32_at(fixed - 4) as usize;
        let len = bytes.u32_at(start) as usize;
        if count > 0xffff || bytes.len() != fixed + 2 * count || len > 32 {
            return Err(-2);
        }
        let target = &bytes[peer..peer + 6];
        let selected = self
            .networks
            .iter()
            .find(|ap| {
                bytes[start + 4..start + 4 + len] == ap.ssid
                    && (target == [0xff; 6]
                        || target == ap.peer
                        || (start == 4 && bytes[62] & 1 != 0))
                    && (count == 0 || (0..count).any(|i| bytes.u16_at(fixed + 2 * i) == ap.channel))
            })
            .cloned();
        *self.association(interface) = selected;
        if let Some(ap) = self.association(interface).as_ref() {
            let bssid = ap.peer;
            self.link_event(interface, bssid, true);
            self.emit(interface, 0, 0, 0, bssid, &[]);
            self.emit(interface, 16, 0, 1, bssid, &[]);
        } else {
            self.emit(interface, 0, 3, 0, [0; 6], &[]);
        }
        Ok(vec![])
    }
    fn load(&mut self, which: &str, value: &[u8]) -> Reply {
        if value.len() < 16
            || !value.len().is_multiple_of(8)
            || value.u16_at(2) != 2
            || value.u16_at(0) >> 12 != 1
        {
            return Err(-2);
        }
        let payload = value[12..].get(..value.u32_at(4) as usize).ok_or(-2i16)?;
        let blob = if which == "clmload" {
            &mut self.clm
        } else {
            &mut self.txcap
        };
        if value[0] & 2 != 0 {
            blob.clear();
        }
        blob.extend(payload);
        Ok(vec![])
    }
    fn create(&mut self, bytes: &[u8]) -> Reply {
        if bytes.len() < 20 {
            return Err(-2);
        }
        let (role, flags, mac) = match bytes.u16_at(0) {
            2 => (bytes[14], bytes[4], 8),
            3 if bytes.len() >= 28 => (bytes[6], bytes[8], 12),
            _ => return Err(-2),
        };
        let id = (1..4)
            .find(|i| !self.interfaces.contains_key(i))
            .ok_or(-22i16)?;
        let bss = id + 2;
        let address = if flags & 2 != 0 {
            bytes.array_at(mac)
        } else {
            let mut a = self.mac;
            a[5] ^= id;
            a
        };
        if role == 10 {
            if !self.up || self.art.is_some() || self.joined.is_some() {
                return Err(-16);
            }
            self.art = Some(Art {
                interface: id,
                mac: address,
                ..Art::default()
            });
        }
        if role == 3
            && let Some(nan) = &mut self.nan
        {
            if !nan.enabled || nan.interfaces.values().any(|v| *v == address) {
                return Err(-16);
            }
            nan.interfaces.insert(id, address);
        }
        self.interfaces.insert(id, (bss, role));
        self.emit(
            id,
            54,
            0,
            0,
            address,
            &[
                id,
                1,
                0,
                bss,
                match role {
                    10 => 5,
                    3 => 9,
                    _ => role,
                },
            ],
        );
        let mut out = vec![0; 28];
        if bytes[0] == 3 {
            out[0] = 2;
            out[2] = 28;
            out[4..10].copy_from_slice(&address);
            out[10] = bss;
            out[11] = id;
        } else {
            out[0] = 1;
            out[2..8].copy_from_slice(&address);
            out[24] = bss;
            out.truncate(26);
        }
        Ok(out)
    }

    fn iovar(&mut self, interface: u8, set: bool, bytes: &[u8]) -> Reply {
        let end = bytes.iter().position(|b| *b == 0).ok_or(-2i16)?;
        let name = core::str::from_utf8(&bytes[..end]).map_err(|_| -2i16)?;
        let rest = &bytes[end + 1..];
        let (bss, name, value) = if let Some(name) = name.strip_prefix("bsscfg:") {
            if rest.len() < 4 {
                return Err(-2);
            }
            (rest.u32_at(0), name, &rest[4..])
        } else {
            (0, name, rest)
        };
        if let Some(art) = self.art.as_mut()
            && art.interface == interface
            && set
            && bss == 0
        {
            return art.configure(name, value);
        }
        match (set, name) {
            (true, "rssi_monitor" | "bcn_li_dtim" | "lpas" | "bcn_to_dly" | "bcn_li_bcn") => {
                if bss != 0 {
                    return Err(-2);
                }
                return self.configure_signal(interface, name, value);
            }
            (_, "proxd") if bss == 0 && interface == 0 => return self.proxd(set, value),
            (_, "twt") if bss == 0 => return self.twt_command(interface, None, set, value),
            (true, "link:twt") if bss == 0 && value.len() >= 4 => {
                let link = u8::try_from(value.u32_at(0)).map_err(|_| -2i16)?;
                return self.twt_command(interface, Some(link), true, &value[4..]);
            }
            (false, "wlc_ver") if bss == 0 && interface == 0 => {
                let mut version = vec![1, 0, 16, 0, 20, 0, 2, 0, 0, 0, 43, 0];
                for v in self.wlc_version {
                    version.extend_from_slice(&v.to_le_bytes());
                }
                return Ok(version);
            }
            (_, "apsta" | "vndr_ie" | "actframe_ver" | "actframe" | "actframe_abort")
                if self.direct.is_some() =>
            {
                return self.p2p(interface, bss, set, name, value);
            }
            (_, name) if name == "p2p" || name.starts_with("p2p_") => {
                return self.p2p(interface, bss, set, name, value);
            }
            (_, "nan") if bss == 0 && interface == 0 => return self.nan_batch(set, value),
            (
                _,
                "apf_ver" | "apf_size_limit" | "apf_pkt_dload" | "pkt_filter_enable"
                | "pkt_filter_mode" | "pkt_filter_delete" | "apf_buf_get",
            ) if bss == 0 && self.packet_filter.is_some() => {
                return self
                    .packet_filter
                    .as_mut()
                    .ok_or(-23i16)?
                    .control(interface, set, name, value);
            }
            (_, "pfn" | "pfnclear" | "pfn_set" | "pfn_add" | "pfn_cfg")
                if bss == 0 && self.preferred.is_some() =>
            {
                return self
                    .preferred
                    .as_mut()
                    .ok_or(-23i16)?
                    .command(interface, set, name, value);
            }
            (_, "mlo" | "eht") if bss == 0 && self.multi_link.is_some() => {
                return self
                    .multi_link
                    .as_mut()
                    .ok_or(-23i16)?
                    .control(interface, self.mac, name, set, value);
            }
            (false, "interface_create") => return self.create(value),
            (true, "interface_remove") => {
                let (index, role) = self.interfaces.get(&interface).copied().ok_or(-2i16)?;
                if u32::from(index) != bss {
                    return Err(-2);
                }
                let mut peer = self.mac;
                let mut role = role;
                if role == 3 {
                    if let Some(nan) = &mut self.nan {
                        peer = *nan.interfaces.get(&interface).ok_or(-2i16)?;
                        if nan.paths.values().any(|v| *v == peer) {
                            return Err(-16);
                        }
                        nan.interfaces.remove(&interface);
                    }
                    role = 9;
                }
                if role == 10 {
                    let art = self.art.ok_or(-2i16)?;
                    if art.monitor {
                        return Err(-16);
                    }
                    peer = art.mac;
                    role = 5;
                    self.art = None;
                }
                self.emit(interface, 54, 0, 0, peer, &[interface, 2, 0, index, role]);
                self.interfaces.remove(&interface);
                self.secondary.remove(&interface);
                self.signals.remove(&interface);
            }
            (true, "scanmac") => match value {
                [0, 0, 4, 0, 0, 0, 0, 0] => self.scan_address = None,
                [0, 0, 4, 0, 1, 0, 0, 0] => {
                    self.scan_address.get_or_insert((self.mac, [0; 6], 0));
                }
                [2, 0, 16, 0, .., 0, 0] if value.len() == 20 && self.scan_address.is_some() => {
                    let bits = value.u16_at(16);
                    if bits > 63
                        || bits.trailing_zeros() >= 4
                        || value[10] & 3 != 0
                        || value[4] & 1 != 0
                        || value[4..10] == [0; 6]
                    {
                        return Err(-2);
                    }
                    self.scan_address = Some((value.array_at(4), value.array_at(10), bits));
                }
                _ => return Err(-2),
            },
            (false, "scan_ver") => return Ok(vec![1, 0, 6, 0, 4, 0]),
            (false, "join_ver") => return Ok(vec![1, 0, 8, 0, 3, 0, 0, 0]),
            (false, "cur_etheraddr") => return Ok(self.mac.to_vec()),
            (false, _) => return self.values.get(&(bss, name.to_owned())).cloned().ok_or(-23),
            (true, "cur_etheraddr") => self.mac = value.try_into().map_err(|_| -2i16)?,
            (true, "escan") => return self.scan(interface, value, None),
            (true, "join") => {
                if let Some(g) = self.direct_group(interface)
                    && (g.role != 0 || g.disabled || u32::from(g.bss) != bss)
                {
                    return Err(-2);
                }
                return self.join(interface, value);
            }
            (true, "bss") => {
                if let Some(g) = self.direct_group(interface) {
                    if value.len() != 8
                        || value.u32_at(0) != u32::from(g.bss)
                        || g.role == 0
                        || g.disabled
                        || g.ssid.is_empty()
                    {
                        return Err(-2);
                    }
                    g.up = value.u32_at(4) != 0;
                    return Ok(vec![]);
                }
            }
            (true, "clmload" | "txcapload") => return self.load(name, value),
            (true, "event_msgs_ext") => {
                if value.len() != 32 || value[0] != 1 || value[2] != 28 {
                    return Err(-2);
                }
                for (slot, &bits) in self.mask.iter_mut().zip(&value[4..]) {
                    match value[1] {
                        1 => *slot |= bits,
                        2 => *slot &= !bits,
                        _ => return Err(-2),
                    }
                }
            }
            (true, "wsec_key") if value.len() != 164 || value.u32_at(4) > 32 => return Err(-2),
            _ => {}
        }
        self.values.insert((bss, name.to_owned()), value.to_vec());
        Ok(vec![])
    }
    fn request(&mut self, interface: u8, code: u32, input: &[u8]) -> Reply {
        match code {
            1 => return Ok(2u32.to_le_bytes().to_vec()),
            2 | 3 => self.up = code == 2,
            26 => {
                if let Some(g) = self.direct_group(interface) {
                    if input.len() != 36
                        || !(1..=32).contains(&input.u32_at(0))
                        || g.role == 0
                        || g.disabled
                    {
                        return Err(-2);
                    }
                    g.ssid = input[4..4 + input.u32_at(0) as usize].to_vec();
                }
            }
            52 => {
                let peer = self.association(interface).take().ok_or(-17i16)?.peer;
                self.link_event(interface, peer, false);
                self.signals.remove(&interface);
                if let Some(engine) = self.twt.as_mut() {
                    engine.leave(interface);
                }
                self.emit(interface, 16, 0, 0, peer, &[]);
            }
            75 | 77 => {
                if input != [0; 4] {
                    return Err(-2);
                }
                self.association(interface).as_ref().ok_or(-17i16)?;
                let value = if code == 75 {
                    AccessPoint::PERIOD
                } else {
                    AccessPoint::DTIM
                };
                return Ok(u32::from(value).to_le_bytes().to_vec());
            }
            108 => {
                let art = self.art.as_mut().ok_or(-2i16)?;
                if input.len() != 4
                    || art.interface != interface
                    || !art.enable
                    || input.u32_at(0) > 1
                {
                    return Err(-2);
                }
                art.monitor = input.u32_at(0) == 1;
            }
            127 => {
                return Ok(
                    i32::from(self.association(interface).as_ref().ok_or(-17i16)?.rssi)
                        .to_le_bytes()
                        .to_vec(),
                );
            }
            136 => {
                let mut result = input.get(..4).ok_or(-2i16)?.to_vec();
                result.extend(self.association(interface).as_ref().ok_or(-17i16)?.bss());
                return Ok(result);
            }
            262 | 263 => return self.iovar(interface, code == 263, input),
            268 if input.len() != 262 || input.u16_at(0) > 256 => return Err(-2),
            _ => {}
        }
        Ok(vec![])
    }
    pub(super) fn command(&mut self, interface: u8, code: u32, input: &[u8]) -> (i16, Vec<u8>) {
        if let Some((skip, status)) = self.reject {
            if skip == 0 {
                self.reject = None;
                return (status, vec![]);
            }
            self.reject = Some((skip - 1, status));
        }
        match self.request(interface, code, input) {
            Ok(data) => (0, data),
            Err(code) => (code, vec![]),
        }
    }
}
