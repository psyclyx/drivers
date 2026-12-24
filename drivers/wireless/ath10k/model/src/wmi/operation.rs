//! Simulated virtual interfaces and firmware confirmations.
use super::{BusAddr, ByteSource, Ctx, Engine, Fault, MacAddr, Model, Tlvs, svc};
use qca_fw::htc::msg;
use wlan::frame::Frame;
mod nan;
pub use nan::{Discovery, Service};
mod offload;
mod path;
pub use path::Path;
mod regulatory;
mod roaming;
pub use roaming::Roaming;
mod spectral;
mod stats;
pub use offload::Filters;

/// State obtained from virtual interface commands.
#[derive(Debug, Default)]
pub struct Interface {
    /// Source address.
    pub mac: MacAddr,
    /// WMI type and subtype.
    pub role: [u32; 2],
    /// Frequency after start.
    pub channel: Option<u32>,
    /// Activated BSSID.
    pub bssid: Option<MacAddr>,
    /// Enabled wake triggers.
    pub events: u32,
    /// Programmed pattern slots.
    pub patterns: u32,
    /// Configured preferred networks.
    pub networks: u32,
    /// Firmware RX steering to IPA.
    pub ipa: bool,
    /// Installed responder and sleep policy.
    pub filters: Filters,
    /// Station-side scan and neighbor policy.
    pub roaming: Roaming,
    /// Active beacon.
    pub beacon: Vec<u8>,
    /// Probe response template.
    pub probe: Vec<u8>,
}

fn schema(id: u32) -> Option<(u16, usize)> {
    Some(match id {
        0x28001 => (257, 4),
        0x38002 => (503, 56),
        0x38004 => (505, 4),
        0x3001 => (77, 100),
        0x3002 => (78, 16),
        0x3003 => (79, 4),
        0x4001 => (81, 24),
        0x4003 => (82, 12),
        0x4004 => (165, 12),
        0x4005 => (166, 4),
        0x15001 => (141, 76),
        0x15002 => (142, 12),
        0x16001 => (143, 20),
        0x16009 => (417, 4),
        0x1600c => (602, 20),
        0x4010 => (342, 4),
        0x5001 => (86, 20),
        0x5002 => (87, 4),
        0x5003 | 0x5004 => (88, 72),
        0x5005 => (92, 16),
        0x5006 => (93, 4),
        0x5007 => (94, 4),
        0x5008 => (95, 12),
        0x5009 => (96, 92),
        0x500d => (199, 116),
        0x5022 => (772, 4),
        0x6001 => (97, 16),
        0x6002 => (98, 12),
        0x6003 => (99, 16),
        0x6004 => (100, 20),
        0x6005 => (101, 76),
        0x7003 => (103, 12),
        0x7008 => (422, 28),
        0x7007 => (104, 8),
        0x9001 => (108, 8),
        0x9002 => (109, 12),
        0xe001 => (130, 20),
        0x11001 => (115, 8),
        0x11002 => (116, 4),
        0x13001 => (179, 12),
        0x13002 => (136, 12),
        0x13003 => (137, 12),
        0x13004 => (119, 12),
        0x13005 => (120, 4),
        0x1300a => (325, 4),
        0x18001 => (144, 112),
        0x1d001 => (149, 4),
        0x2e001 => (348, 12),
        _ => regulatory::schema(id)
            .or_else(|| roaming::schema(id))
            .or_else(|| offload::schema(id))?,
    })
}

enum Answer {
    Credit,
    Reply(u32, u16, Vec<u32>),
}
use Answer::{Credit, Reply};

impl Model {
    /// What the next beacon reception report says.
    pub const fn set_reception(&mut self, words: [u32; 10]) {
        self.radio.reception = words;
    }
    /// End the current scan asynchronously.
    pub fn scan_complete(&mut self, cx: &mut Ctx, reason: u32) {
        if let Some([scan, owner, vdev]) = self.radio.scan.take() {
            self.response(cx, 0x3001, None, |w| {
                w.words(36, &[2, reason, 0, owner, scan, vdev]).unwrap();
            });
        }
    }
    /// Deliver a management frame as a firmware event.
    pub fn management_rx(&mut self, cx: &mut Ctx, channel: u32, status: u32, bytes: &[u8]) {
        if bytes.len() > 1900 {
            self.violations.push("oversized management RX");
            return;
        }
        self.response(cx, 0x7001, None, |w| {
            w.words(
                44,
                &[
                    channel,
                    35,
                    6000,
                    0,
                    bytes.len() as u32,
                    status,
                    35,
                    34,
                    0,
                    0,
                ],
            )
            .unwrap();
            w.push(17, bytes).unwrap();
        });
    }
    fn rejected(&self) -> u32 {
        if let Fault::Status(code) = self.fault {
            code
        } else {
            0
        }
    }

    pub(super) fn operation(
        &mut self,
        cx: &mut Ctx,
        id: u32,
        body: &[u8],
        credit: Option<u8>,
    ) -> Option<()> {
        let (tag, len) = schema(id)?;
        let head = Tlvs::new(body).next()?.ok()?;
        if head.tag != tag || head.value.len() != len && !(id == 0x13003 && head.value.len() == 24)
        {
            return None;
        }
        let v = head.value;
        if self.radio.sleeping.is_some() && !matches!(id, 0x11002 | 0x13005 | 0x1300a) {
            return None;
        }
        if roaming::schema(id).is_some() {
            return self.roam_command(cx, id, body, v, credit);
        }
        if regulatory::schema(id).is_some() {
            return self.regulatory(cx, id, body, v, credit);
        }
        let x = v.u32_at(0);
        let reply = match id {
            0x28001 => return self.nan_command(cx, body, credit),
            0x38002 => return self.initiate(cx, v, body, credit),
            0x38004 => return self.end_path(cx, v, body, credit),
            0x3001..=0x3003 => self.scan_command(id, v, body)?,
            0x15001 | 0x15002 => {
                self.configure_spectral(id, v)?;
                Credit
            }
            0x4004 => {
                if v.u32_at(4) & !0x3ef != 0 || v.u32_at(8) > 1 {
                    return None;
                }
                self.radio.log_filter = v.u32_at(4);
                Credit
            }
            0x4005 => {
                self.radio.log_filter = 0;
                Credit
            }
            0x16009 => {
                let words = Tlvs::find(body, 16).ok()?;
                if x.checked_mul(4)? as usize != words.len() {
                    return None;
                }
                for word in words.as_chunks::<4>().0 {
                    let val = word.u32_at(0);
                    if val >> 18 != 0 {
                        return None;
                    }
                    if val & (1 << 17) != 0 {
                        self.radio.subscriptions.insert(val & 0x1ffff);
                    } else {
                        self.radio.subscriptions.remove(&val);
                    }
                }
                Credit
            }
            0x16001 | 0x1600c => return self.counters(cx, id, v, credit),
            0x4010 => Reply(0x4008, 343, vec![48, 0]),
            0x5022 => {
                let port = self.radio.ports.get(&u8::try_from(x).ok()?)?;
                if port.role[0] != 2 {
                    return None;
                }
                Reply(0x500b, 773, [&[x][..], &self.radio.reception].concat())
            }
            0x5001..=0x5009 | 0x500d => self.interface_command(id, v, body)?,
            0x6001..=0x6005 => self.peer_command(cx, id, v, body)?,
            0x7003 | 0x7008 | 0x7007 => self.frame_command(cx, id, v, body)?,
            0x1300a if x == 0 => {
                if !self.radio.d0 {
                    return None;
                }
                self.radio.d0 = false;
                self.radio.sleeping = None;
                Reply(0x13002, 326, vec![0])
            }
            0x11001 | 0x13004 | 0x1300a => {
                let wow = id != 0x11001;
                if wow && x != 1 || self.radio.sleeping.is_some() {
                    return None;
                }
                if id == 0x13004 {
                    self.radio.policy = [v.u32_at(4), v.u32_at(8)];
                    if self.radio.policy[0] > 1 || self.radio.policy[1] & !0x3e8 != 0 {
                        return None;
                    }
                }
                if let Fault::SuspendRejected(code) = self.fault {
                    self.message(cx, Engine::Event, 0, &[7, 0, code, 0], credit);
                    return Some(());
                }
                self.radio.d0 = id == 0x1300a;
                self.radio.sleeping = Some(wow);
                if self.fault != Fault::NoSuspend {
                    self.message(
                        cx,
                        Engine::Event,
                        0,
                        &u32::from(msg::SEND_SUSPEND_COMPLETE).to_le_bytes(),
                        credit,
                    );
                    return Some(());
                }
                Credit
            }
            0x11002 | 0x13005 => {
                let wow = id == 0x13005;
                if self.radio.d0 || self.radio.sleeping != Some(wow) {
                    return None;
                }
                self.radio.sleeping = None;
                let reason = if let Fault::WakeReason(r) = self.fault {
                    r
                } else {
                    0
                };
                if wow {
                    self.radio.resume_flags = x;
                    Reply(0x13001, 49, vec![0, 0, reason, 0])
                } else {
                    Credit
                }
            }
            _ if offload::schema(id).is_some() => self.power_command(id, v, body)?,
            0x13001..=0x13003 | 0x18001 => {
                self.wake_command(id, v, body)?;
                Credit
            }
            0x1d001 => Reply(id, 54, vec![x]),
            0x2e001 => {
                let port = self.radio.ports.get_mut(&u8::try_from(v.u32_at(4)).ok()?)?;
                if x != u32::from(port.role[0] == 2) || v.u32_at(8) > 1 || port.bssid.is_none() {
                    return None;
                }
                port.ipa = v.u32_at(8) != 0;
                Credit
            }
            _ => Credit,
        };
        if let Reply(event, tag, words) = reply {
            self.response(cx, event, credit, |w| w.words(tag, &words).unwrap());
        } else if let Some(eid) = credit {
            self.message(cx, Engine::Event, eid, &[], credit);
        }
        Some(())
    }

    fn scan_command(&mut self, id: u32, v: &[u8], body: &[u8]) -> Option<Answer> {
        if id == 0x3003 {
            let nested = Tlvs::find(body, 18).ok()?;
            self.radio.channels.clear();
            for item in Tlvs::new(nested) {
                let entry = item.ok()?;
                if entry.tag != 80 || entry.value.len() != 24 {
                    return None;
                }
                self.radio.channels.push(entry.value.u32_at(0));
            }
            return (self.radio.channels.len() == v.u32_at(0) as usize).then_some(Credit);
        }
        let (kind, reason, [scan, owner, vdev]) = if id == 0x3001 {
            let token = [v.u32_at(0), v.u32_at(4), v.u32_at(8)];
            let mut arrays = Tlvs::new(body).skip(1);
            for (tag, len) in [
                (16, v.u32_at(64).checked_mul(4)?),
                (19, v.u32_at(72).checked_mul(36)?),
                (19, v.u32_at(68).checked_mul(8)?),
                (17, v.u32_at(76).checked_next_multiple_of(4)?),
            ] {
                let item = arrays.next()?.ok()?;
                if item.tag != tag || item.value.len() != len as usize {
                    return None;
                }
            }
            if self.radio.scan.is_some() || !self.radio.ports.contains_key(&(token[2] as u8)) {
                return None;
            }
            self.radio.scan = Some(token);
            (1, 0, token)
        } else {
            let token = self.radio.scan.take()?;
            if token[..2] != [v.u32_at(4), v.u32_at(0)] {
                return None;
            }
            (2, 1, token)
        };
        Some(Reply(0x3001, 36, vec![kind, reason, 0, owner, scan, vdev]))
    }

    fn interface_command(&mut self, id: u32, v: &[u8], body: &[u8]) -> Option<Answer> {
        let i = v.u32_at(0);
        if i >= 4 {
            return None;
        }
        let vi = i as u8;
        let status = self.rejected();
        if id == 0x5001 {
            let port = Interface {
                mac: MacAddr(v.array_at(12)),
                role: [v.u32_at(4), v.u32_at(8)],
                ..Interface::default()
            };
            return self
                .radio
                .ports
                .insert(vi, port)
                .is_none()
                .then_some(Credit);
        }
        let port = self.radio.ports.get_mut(&vi)?;
        Some(match id {
            0x5002 => {
                if port.channel.is_some() || self.radio.paths.contains_key(&vi) {
                    return None;
                }
                self.radio.ports.remove(&vi)?;
                self.radio.slots.retain(|e| e.0 != vi);
                Reply(0x5006, 450, vec![i])
            }
            0x5003 | 0x5004 => {
                let ch = Tlvs::find(body, 80).ok()?;
                if ch.len() != 24 || v.u32_at(20) > 32 || port.channel.is_some() != (id == 0x5004) {
                    return None;
                }
                if (port.role[0] == 4) != (v.u32_at(8) == 0 && v.u32_at(12) == 0) {
                    return None;
                }
                if status == 0 {
                    port.channel = Some(ch.u32_at(0));
                }
                Reply(0x5001, 40, vec![i, v.u32_at(4), id - 0x5003, status])
            }
            0x5005 => {
                port.channel?;
                if matches!(port.role[0], 4 | 7) && (v.u32_at(4) != 0 || v[8..14] != port.mac.0) {
                    return None;
                }
                port.bssid = Some(MacAddr(v.array_at(8)));
                Credit
            }
            0x5006 => {
                port.channel.take()?;
                Reply(0x5002, 41, vec![i])
            }
            0x5007 => {
                port.bssid.take()?;
                Credit
            }
            0x5009 => {
                let slot = v.u32_at(12);
                let flags = v.u32_at(16);
                let material = Tlvs::find(body, 17).ok()?;
                if material.len() != v.u32_at(80) as usize || slot >= 4 {
                    return None;
                }
                if status == 0 {
                    let key = (vi, MacAddr(v.array_at(4)), slot as u8, flags == 1);
                    if material.is_empty() {
                        self.radio.slots.remove(&key);
                    } else {
                        self.radio.slots.insert(key);
                    }
                }
                Reply(
                    0x5003,
                    42,
                    vec![i, v.u32_at(4), v.u32_at(8), slot, flags, status],
                )
            }
            _ => Credit,
        })
    }

    fn peer_command(&mut self, cx: &mut Ctx, id: u32, v: &[u8], body: &[u8]) -> Option<Answer> {
        let assoc = id == 0x6005;
        let vi = v.u32_at(if assoc { 8 } else { 0 });
        let off = if assoc { 0 } else { 4 };
        let key = (vi as u8, MacAddr(v.array_at(off)));
        let endpoint = self.endpoint(svc::HTT_DATA_MSG)?;
        let mut words = vec![vi, v.u32_at(off), v.u32_at(off + 4)];
        Some(match id {
            0x6001 => {
                let port = self.radio.ports.get(&key.0)?;
                let kind = v.u32_at(12);
                if port.role[0] == 7 && key.1 != port.mac {
                    if kind != 4 || self.radio.paths.get(&key.0)?.peer != Some(key.1) {
                        return None;
                    }
                } else if kind == 4 {
                    return None;
                }
                let peer = (1..=33).find(|n| !self.radio.peers.values().any(|m| m == n))?;
                if self.radio.peers.insert(key, peer).is_some() {
                    return None;
                }
                let mut b = [0; 12];
                b[0] = 3;
                b[1] = key.0;
                b[2..4].copy_from_slice(&peer.to_le_bytes());
                b[4..10].copy_from_slice(&key.1.0);
                self.message(cx, Engine::Data, endpoint, &b, None);
                Credit
            }
            0x6002 => {
                let peer = self.radio.peers.remove(&key)?;
                let [lo, hi] = peer.to_le_bytes();
                self.message(cx, Engine::Data, endpoint, &[4, 0, lo, hi], None);
                self.radio.slots.retain(|e| (e.0, e.1) != key);
                Reply(0x6007, 451, words)
            }
            0x6005 => {
                self.radio.peers.get(&key)?;
                let mut arrays = Tlvs::new(body).skip(1);
                for (tag, len) in [
                    (17, v.u32_at(68).checked_next_multiple_of(4)?),
                    (17, v.u32_at(72).checked_next_multiple_of(4)?),
                    (102, 16),
                ] {
                    let item = arrays.next()?.ok()?;
                    if item.tag != tag || item.value.len() != len as usize {
                        return None;
                    }
                }
                words.push(self.rejected());
                Reply(0x6006, 434, words)
            }
            _ => {
                self.radio.peers.get(&key)?;
                Credit
            }
        })
    }

    fn frame_command(&mut self, cx: &mut Ctx, id: u32, v: &[u8], body: &[u8]) -> Option<Answer> {
        let bytes = Tlvs::find(body, 17).ok()?;
        if id == 0x7008 {
            let n = v.u32_at(20) as usize;
            let addr = BusAddr(v.u64_at(12));
            if n > 65535
                || v.u32_at(24) as usize != bytes.len()
                || bytes.len() != n.min(64).next_multiple_of(4)
            {
                return None;
            }
            let mut frame = vec![0; n];
            cx.read(addr, &mut frame);
            if frame[..n.min(64)] != bytes[..n.min(64)] {
                return None;
            }
            self.radio.management.push(frame);
            return Some(if self.fault == Fault::NoMgmt {
                Credit
            } else {
                Reply(0x7006, 423, vec![v.u32_at(4), 0, 0, 9, 39])
            });
        }
        let port = self.radio.ports.get_mut(&(v.u32_at(0) as u8))?;
        let frame = bytes.get(..v.u32_at(v.len() - 4) as usize)?;
        Frame::parse(frame).ok()?.beacon().ok()?;
        if id == 0x7003 {
            port.beacon = frame.to_vec();
        } else {
            port.probe = frame.to_vec();
        }
        Some(Credit)
    }

    fn wake_command(&mut self, id: u32, v: &[u8], body: &[u8]) -> Option<()> {
        if id == 0x18001 {
            let port = self.radio.ports.get_mut(&(v.u32_at(4) as u8))?;
            let count = v.u32_at(44);
            if count > 16 || Tlvs::find(body, 18).ok()?.len() != count as usize * 76 {
                return None;
            }
            port.networks = count;
        } else {
            let port = self.radio.ports.get_mut(&(v.u32_at(0) as u8))?;
            let slot = v.u32_at(4);
            if slot >= 22 {
                return None;
            }
            match id {
                0x13001 if v.u32_at(8) == 6 => {
                    let a = Tlvs::new(body)
                        .skip(1)
                        .collect::<Result<Vec<_>, _>>()
                        .ok()?;
                    if a.len() != 6
                        || a[..4].iter().any(|v| v.tag != 18 || !v.value.is_empty())
                        || a[4].tag != 16
                        || !a[4].value.is_empty()
                        || a[5].tag != 16
                        || a[5].value.len() != 4
                    {
                        return None;
                    }
                    port.filters.router = Some((slot as u8, a[5].value.u32_at(0) as u16));
                    port.patterns |= 1 << slot;
                }
                0x13001 => {
                    let array = Tlvs::find(body, 18).ok()?;
                    let bitmap = Tlvs::find(array, 180).ok()?;
                    if bitmap.len() != 312 || bitmap.u32_at(308) != slot || bitmap.u32_at(300) > 148
                    {
                        return None;
                    }
                    port.patterns |= 1 << slot;
                }
                0x13002 => {
                    if v.u32_at(8) == 6 {
                        port.filters.router = None;
                    }
                    port.patterns &= !(1 << slot);
                }
                0x13003 if v.len() == 24 => {
                    if slot == 1 {
                        port.events |= v.u32_at(8);
                        port.filters.high_events |= v.u32_at(12);
                    } else {
                        port.events &= !v.u32_at(8);
                        port.filters.high_events &= !v.u32_at(12);
                    }
                }
                _ if slot == 1 => port.events |= v.u32_at(8),
                _ => port.events &= !v.u32_at(8),
            }
        }
        Some(())
    }
}
