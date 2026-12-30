//! Decode station power offload messages independently of the host.
use super::{Answer, ByteSource, Credit, MacAddr, Model, Reply, Tlvs};

/// Power policy learned through WMI.
#[derive(Debug, Default)]
pub struct Filters {
    /// Responding IPv4 addresses.
    pub arp: Vec<[u8; 4]>,
    /// Primary IPv6 targets.
    pub ns: Vec<[u8; 16]>,
    /// Previously installed group refresh material is active.
    pub gtk: bool,
    /// Successful synthetic refresh count.
    pub count: u32,
    /// Current synthetic replay counter.
    pub replay: u64,
    /// Method and interval in seconds.
    pub keepalive: Option<(u32, u32)>,
    /// Multicast address filters.
    pub multicast: Vec<MacAddr>,
    /// Enhanced multicast active.
    pub enhanced: bool,
    /// Hardware filters.
    pub hardware: u32,
    /// Enabled wake events 32..63.
    pub high_events: u32,
    /// Action frame masks.
    pub actions: Vec<u32>,
    /// Beacon change masks.
    pub beacon: Vec<u32>,
    /// Channel switch announcements are reported.
    pub switches: bool,
    /// Router filter slot and threshold.
    pub router: Option<(u8, u16)>,
    /// Neighbor advertisement filter.
    pub na: bool,
    /// SA Query retry interval and count.
    pub sa: Option<(u32, u32)>,
}

pub(super) fn schema(id: u32) -> Option<(u16, usize)> {
    Some(match id {
        0x12001 => (117, 4),
        0x12002 => (118, 4),
        0x1300e => (416, 8),
        0x13011 => (537, 40),
        0x17001 => (123, 12),
        0x19001 => (91, 48),
        0x1a001 => (146, 8),
        0x1c005 => (127, 16),
        0x1d009 => (213, 20),
        0x1d012 => (523, 8),
        0x1d015 => (551, 12),
        0x35001 => (438, 12),
        0x3b001 => (620, 12),
        _ => return None,
    })
}

impl Filters {
    fn addresses(&mut self, body: &[u8], extra: usize) -> Option<()> {
        let mut tlvs = Tlvs::new(body).skip(1);
        let mut get = |length| {
            let x = tlvs.next()?.ok()?;
            (x.tag == 18 && x.value.len() == length).then_some(x.value)
        };
        if extra > 14 {
            return None;
        }
        let first = get(160)?;
        let arp = get(48)?;
        let ext = if extra == 0 {
            &[][..]
        } else {
            get(extra * 80)?
        };
        if tlvs.next().is_some() {
            return None;
        }
        self.arp.clear();
        self.ns.clear();
        for entry in Tlvs::new(arp) {
            let t = entry.ok()?;
            if t.tag != 124 || t.value.len() != 20 || t.value.u32_at(0) >= 8 {
                return None;
            }
            if t.value[0] & 1 != 0 {
                self.arp.push(t.value.array_at(4));
            }
        }
        for entry in Tlvs::new(first).chain(Tlvs::new(ext)) {
            let t = entry.ok()?;
            if t.tag != 125 || t.value.len() != 76 || t.value.u32_at(0) >= 16 {
                return None;
            }
            if t.value[0] & 1 != 0 {
                if t.value[36] != 255 {
                    return None;
                }
                self.ns.push(t.value.array_at(4));
            }
        }
        Some(())
    }
    fn gtk(&mut self, v: &[u8], body: &[u8]) -> Option<Answer> {
        match v.u32_at(4) {
            0x0100_0000 => {
                if body.len() != 52 {
                    let nested = Tlvs::find(body, 18).ok()?;
                    let ext = Tlvs::find(nested, 673).ok()?;
                    if ext.len() != 100
                        || ext[..8] != v[..8]
                        || !(16..=64).contains(&ext.u32_at(8))
                        || ext[12..28] != v[8..24]
                        || ext[76..] != v[24..]
                    {
                        return None;
                    }
                }
                self.gtk = true;
                self.replay = v.u64_at(40);
                self.count = 0;
            }
            0x0200_0000 if v[8..] == [0; 40] => self.gtk = false,
            0x0400_0000 if v[8..] == [0; 40] => {
                return Some(Reply(
                    0x19001,
                    59,
                    vec![
                        v.u32_at(0),
                        0,
                        self.count,
                        self.replay as u32,
                        (self.replay >> 32) as u32,
                    ],
                ));
            }
            _ => return None,
        }
        Some(Credit)
    }
    fn multicast(&mut self, op: u32, bytes: &[u8]) -> Option<()> {
        if op == 1 || op == 2 {
            self.multicast.clear();
        }
        for addr in bytes.as_chunks::<8>().0 {
            let mac = MacAddr(addr.array_at(0));
            if !mac.is_multicast() {
                return None;
            }
            if op == 3 {
                self.multicast.retain(|m| *m != mac);
            } else if !self.multicast.contains(&mac) {
                self.multicast.push(mac);
            }
        }
        Some(())
    }
}

impl Model {
    /// Simulate a successful group key refresh without interpreting keys.
    pub fn refresh(&mut self, vdev: u8, replay: u64) -> bool {
        let Some(p) = self.radio.ports.get_mut(&vdev) else {
            return false;
        };
        if !p.filters.gtk || replay <= p.filters.replay {
            return false;
        }
        p.filters.count += 1;
        p.filters.replay = replay;
        true
    }
    pub(super) fn power_command(&mut self, id: u32, v: &[u8], body: &[u8]) -> Option<Answer> {
        let i = v.u32_at(if id == 0x17001 { 4 } else { 0 });
        let p = &mut self.radio.ports.get_mut(&u8::try_from(i).ok()?)?.filters;
        let words = |b: &[u8]| {
            b.as_chunks::<4>()
                .0
                .iter()
                .copied()
                .map(u32::from_le_bytes)
                .collect::<Vec<_>>()
        };
        match id {
            0x12001 => {
                p.beacon.clear();
                for map in Tlvs::new(body).skip(1) {
                    let t = map.ok()?;
                    if t.tag != 16 || t.value.len() != 32 {
                        return None;
                    }
                    p.beacon.extend(words(t.value));
                }
                if p.beacon.len() != 16 {
                    return None;
                }
            }
            0x12002 => p.beacon.clear(),
            0x1300e => p.na = v.u32_at(4) == 1,
            0x13011 => {
                let masks = words(Tlvs::find(body, 16).ok()?);
                if masks.len() != 256 {
                    return None;
                }
                p.actions.resize(256, 0);
                for (a, m) in p.actions.iter_mut().zip(masks) {
                    *a = match v.u32_at(4) {
                        0 => 0,
                        1 => m,
                        2 => *a | m,
                        3 => *a & !m,
                        _ => return None,
                    };
                }
            }
            0x17001 => p.addresses(body, v.u32_at(8) as usize)?,
            0x19001 => return p.gtk(v, body),
            0x1a001 => p.switches = v.u32_at(4) == 1,
            0x1c005 => {
                let arp = Tlvs::find(body, 128).ok()?;
                if arp.len() != 16 || v.u32_at(4) != u32::from(v.u32_at(12) != 0) {
                    return None;
                }
                p.keepalive = (v.u32_at(4) == 1).then_some((v.u32_at(8), v.u32_at(12)));
            }
            0x1d009 => p.multicast(
                match v.u32_at(8) {
                    1 => 4,
                    2 => 3,
                    _ => return None,
                },
                &v[12..20],
            )?,
            0x1d012 => p.enhanced = v.u32_at(4) == 1,
            0x1d015 => {
                let addresses = Tlvs::find(body, 19).ok()?;
                if addresses.len() != v.u32_at(8) as usize * 8 {
                    return None;
                }
                p.multicast(v.u32_at(4), addresses)?;
            }
            0x35001 => p.sa = Some((v.u32_at(4), v.u32_at(8))),
            0x3b001 if v.u32_at(4) == 1 => p.hardware = v.u32_at(8),
            0x3b001 if v.u32_at(8) == u32::MAX => p.hardware = 0,
            _ => return None,
        }
        Some(Credit)
    }
}
