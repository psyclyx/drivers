//! Independent interpreter for the firmware's Wi-Fi Direct iovars.
mod action;
use super::{Reply, Station};
pub use action::{Actions, Transmission};
use hw::ByteSource;
use std::collections::BTreeMap;

const DISCOVERY: u8 = 1;

/// One synthetic P2P group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct DirectGroup {
    /// Group address.
    pub address: [u8; 6],
    /// Firmware BSS index.
    pub bss: u8,
    /// Dedicated P2P role, 0 client, 1 owner or 2 dynamic owner.
    pub role: u8,
    /// Last programmed chanspec.
    pub channel: u16,
    /// Group client association, separate from the infrastructure BSS.
    pub joined: Option<super::AccessPoint>,
    /// SSID selected by an owner.
    pub ssid: Vec<u8>,
    /// Owner BSS is advertising.
    pub up: bool,
    /// Owner disabled, awaiting deletion.
    pub disabled: bool,
    /// Client traffic window when opportunistic power saving is enabled.
    pub window: Option<u8>,
    /// Current NoA wire descriptor.
    pub absence: Option<Vec<u8>>,
}
impl DirectGroup {
    fn event_role(&self) -> u8 {
        if self.role == 0 { 4 } else { 3 }
    }
}

/// Optional firmware engine. The discovery BSS uses index 1 and
/// remains separate from interfaces carrying group traffic.
#[derive(Default, Debug)]
pub struct Direct {
    /// AP/STA mode.
    pub concurrent: bool,
    /// Discovery device MAC override.
    pub address: Option<[u8; 6]>,
    /// Current state (scan, listen, search), chanspec and dwell.
    pub mode: Option<(u8, u16, u16)>,
    /// Respond on the primary AP channel.
    pub respond: bool,
    /// Discovery exchange format, event scheduling and sent messages.
    pub actions: Actions,
    /// Active virtual interfaces.
    pub groups: BTreeMap<u8, DirectGroup>,
    /// Vendor elements by BSS and target flag.
    pub elements: BTreeMap<(u8, u32), Vec<Vec<u8>>>,
    /// Return an IF ADD in response to an update.
    pub add_on_change: bool,
}
impl Station {
    pub(super) fn direct_group(&mut self, id: u8) -> Option<&mut DirectGroup> {
        self.direct.as_mut()?.groups.get_mut(&id)
    }
    pub(super) fn association(&mut self, id: u8) -> &mut Option<super::AccessPoint> {
        if let Some(group) = self.direct.as_mut().and_then(|d| d.groups.get_mut(&id)) {
            &mut group.joined
        } else if id != 0 {
            self.secondary.entry(id).or_default()
        } else {
            &mut self.joined
        }
    }
    pub(crate) fn clear_direct(&mut self) {
        if let Some(d) = &mut self.direct {
            for (&id, group) in &d.groups {
                self.interfaces.remove(&id);
                self.signals.remove(&id);
                self.values.retain(|(b, _), _| *b != u32::from(group.bss));
            }
            self.values.retain(|(b, _), _| *b != u32::from(DISCOVERY));
            *d = Direct {
                add_on_change: d.add_on_change,
                actions: Actions::new(d.actions.legacy),
                ..Direct::default()
            };
        }
    }
    pub(super) fn p2p(
        &mut self,
        interface: u8,
        bss: u32,
        set: bool,
        name: &str,
        bytes: &[u8],
    ) -> Reply {
        let mut d = self.direct.take().ok_or(-23i16)?;
        let result = d.command(self, (interface, bss), set, name, bytes);
        self.direct = Some(d);
        result
    }
    /// Expire a pending listen dwell. The resulting event is queued
    /// for delivery through the next available event DMA buffer.
    pub fn listen_complete(&mut self) -> bool {
        let Some(d) = &mut self.direct else {
            return false;
        };
        if !matches!(d.mode, Some((1, _, _))) {
            return false;
        }
        d.mode = Some((0, 0, 0));
        self.discovery_event(55, [0; 6], &[])
    }
    /// Inject a P2P probe request or action frame. Supply the complete
    /// RX metadata followed by the received frame.
    pub fn management(&mut self, probe: bool, peer: [u8; 6], bytes: &[u8]) -> bool {
        self.discovery_event(if probe { 72 } else { 75 }, peer, bytes)
    }
    fn discovery_event(&mut self, kind: u8, peer: [u8; 6], bytes: &[u8]) -> bool {
        if self.direct.as_ref().is_none_or(|d| d.mode.is_none())
            || bytes.len() > usize::from(u16::MAX) - 74
        {
            return false;
        }
        let n = self.pending.len();
        self.emit_at((0, DISCOVERY), kind, (0, 0), 0, peer, bytes);
        self.pending.len() > n
    }
}
fn address(data: &[u8]) -> Result<[u8; 6], i16> {
    if data.len() < 6 || data[0] & 1 != 0 || data[..6] == [0; 6] {
        return Err(-2);
    }
    Ok(data.array_at(0))
}
fn flag(data: &[u8]) -> Result<bool, i16> {
    match data {
        [0, 0, 0, 0] => Ok(false),
        [1, 0, 0, 0] => Ok(true),
        _ => Err(-2),
    }
}
impl Direct {
    fn find(&self, data: &[u8]) -> Result<u8, i16> {
        let mac = address(data)?;
        self.groups
            .iter()
            .find_map(|(&i, g)| (g.address == mac).then_some(i))
            .ok_or(-30)
    }
    fn interface(&mut self, s: &mut Station, id: u8, data: &[u8]) -> Reply {
        let mac = address(data)?;
        if data.len() != 10 || data[6] > 2 || data[7] != 0 || data.u16_at(8) == 0 {
            return Err(-2);
        }
        let (id, op) = if id == 0 {
            if data.u16_at(8) & 0x3800 != 0x1000
                || self.find(data).is_ok()
                || self.address == Some(mac)
                || s.mac == mac
            {
                return Err(-2);
            }
            let free = (1..4)
                .find(|n| !s.interfaces.contains_key(n))
                .ok_or(-22i16)?;
            (free, 1)
        } else {
            if id != self.find(data)? || self.groups[&id].disabled {
                return Err(-2);
            }
            (id, if self.add_on_change { 1 } else { 3 })
        };
        let bss = id + 2;
        let group = DirectGroup {
            address: mac,
            bss,
            role: data[6],
            channel: data.u16_at(8),
            disabled: false,
            joined: None,
            ssid: Vec::new(),
            up: false,
            window: None,
            absence: None,
        };
        let role = group.event_role();
        self.groups.insert(id, group);
        s.interfaces.insert(id, (bss, role + 1));
        s.emit(id, 54, 0, 0, mac, &[id, op, 0, bss, role]);
        Ok(vec![])
    }
    fn remove(&mut self, s: &mut Station, data: &[u8], disable: bool) -> Reply {
        if data.len() != 6 {
            return Err(-2);
        }
        let id = self.find(data)?;
        if disable {
            let group = self.groups.get_mut(&id).ok_or(-30i16)?;
            if group.role == 0 || group.disabled {
                return Err(-2);
            }
            group.disabled = true;
            group.up = false;
            s.emit(id, 16, 0, 0, group.address, &[]);
        } else {
            let g = self.groups.remove(&id).ok_or(-30i16)?;
            s.emit(id, 54, 0, 0, g.address, &[id, 2, 0, g.bss, g.event_role()]);
            self.elements.retain(|(b, _), _| *b != g.bss);
            s.interfaces.remove(&id);
            s.signals.remove(&id);
            s.values.retain(|(b, _), _| *b != u32::from(g.bss));
        }
        Ok(vec![])
    }
    fn element(&mut self, id: u8, bss: u32, bytes: &[u8]) -> Reply {
        let cfg = if id == 0 {
            DISCOVERY
        } else {
            self.groups.get(&id).ok_or(-2i16)?.bss
        };
        if bss != u32::from(cfg)
            || bytes.len() < 18
            || bytes[12] != 221
            || bytes.len() != 14 + usize::from(bytes[13])
            || bytes.u32_at(4) != 1
        {
            return Err(-2);
        }
        let target = bytes.u32_at(8);
        if !matches!(target, 1 | 2 | 4 | 16 | 32) {
            return Err(-2);
        }
        let list = self.elements.entry((cfg, target)).or_default();
        let key = &bytes[12..];
        match (&bytes[..4], list.iter().position(|e| e == key)) {
            (b"add\0", None) => list.push(key.to_vec()),
            (b"del\0", Some(i)) => {
                list.remove(i);
            }
            _ => return Err(-2),
        }
        Ok(vec![])
    }
    fn power(&mut self, id: u8, name: &str, data: &[u8]) -> Reply {
        let g = self.groups.get_mut(&id).ok_or(-2i16)?;
        if g.role == 0 || g.disabled {
            return Err(-2);
        }
        match (name, data) {
            ("p2p_ops", [0, 0]) => g.window = None,
            ("p2p_ops", [1, w @ 10..=127]) => g.window = Some(*w),
            ("p2p_noa", [0, 255, 0, 0]) => g.absence = None,
            ("p2p_noa", [0, 1, 0 | 1, 0, ..] | [1, 2, 2, 0, ..])
                if data.len() == 20
                    && data.u32_at(8) > 0
                    && data.u32_at(12) > 0
                    && (1..=255).contains(&data.u32_at(16)) =>
            {
                g.absence = Some(data.to_vec());
            }
            _ => return Err(-2),
        }
        Ok(vec![])
    }
    fn command(
        &mut self,
        s: &mut Station,
        (id, bss): (u8, u32),
        set: bool,
        name: &str,
        data: &[u8],
    ) -> Reply {
        let primary = id == 0 && bss == 0;
        let discovery = id == 0 && bss == u32::from(DISCOVERY);
        match (set, name) {
            (false, "actframe_ver") if primary => return self.actions.version(),
            (false, "p2p") if primary => return Ok(1u32.to_le_bytes().to_vec()),
            (false, "apsta") if primary => {
                return Ok(u32::from(self.concurrent).to_le_bytes().to_vec());
            }
            (true, "apsta") if primary && !s.up && self.mode.is_none() => {
                self.concurrent = flag(data)?;
            }
            (true, "p2p_da_override")
                if primary && self.concurrent && self.mode.is_none() && data.len() == 6 =>
            {
                self.address = Some(address(data)?);
            }
            (true, "p2p_disc") if primary && self.address.is_some() => {
                if flag(data)? {
                    if !s.up || !self.concurrent || self.mode.is_some() {
                        return Err(-16);
                    }
                    self.mode = Some((0, 0, 0));
                } else {
                    if !self.groups.is_empty() || self.actions.active() {
                        return Err(-16);
                    }
                    self.mode = None;
                    self.respond = false;
                    self.elements.clear();
                    s.values.retain(|(b, _), _| *b != u32::from(DISCOVERY));
                }
            }
            _ if self.mode.is_none() => return Err(-16),
            (false, "p2p_dev") if primary => {
                return Ok(u32::from(DISCOVERY).to_le_bytes().to_vec());
            }
            (true, "actframe") if discovery => {
                return self.actions.transmit(s, self.address.ok_or(-16i16)?, data);
            }
            (true, "actframe_abort") if discovery && data == [1, 0, 0, 0] => {
                return self.actions.abort(s);
            }
            (true, "p2p_state") if discovery && data.len() == 6 && data[1] == 0 => {
                let mode = (data[0], data.u16_at(2), data.u16_at(4));
                match mode {
                    (0 | 2, 0, 0) | (1, 1.., 1..) => self.mode = Some(mode),
                    _ => return Err(-2),
                }
            }
            (true, "p2p_resp_ap_chn") if primary => self.respond = flag(data)?,
            (true, "p2p_scan") if discovery && data.starts_with(&[b'E', 0, 0, 0]) => {
                return s.scan(0, &data[4..], Some((DISCOVERY, self.mode.ok_or(-16i16)?.0)));
            }
            (true, "vndr_ie") => return self.element(id, bss, data),
            (true, "p2p_ifadd") if primary => return self.interface(s, 0, data),
            (true, "p2p_ifupd") if id != 0 && bss == 0 => return self.interface(s, id, data),
            (false, "p2p_if") if primary => {
                let i = self.find(data)?;
                let mut out = vec![0; 20];
                out[0] = self.groups[&i].bss;
                out[4..8].copy_from_slice(b"p2p0");
                return Ok(out);
            }
            (true, "p2p_ifdis" | "p2p_ifdel") if primary => {
                return self.remove(s, data, name == "p2p_ifdis");
            }
            (true, "p2p_ops" | "p2p_noa") if bss == 0 => return self.power(id, name, data),
            _ => return Err(-2),
        }
        Ok(vec![])
    }
}
