//! Independent target wake time firmware state and counters.
use super::{Reply, Station};
use hw::ByteSource;
use std::collections::BTreeMap;

#[derive(Default, Debug, Clone, Copy)]
struct Counts {
    total: u32,
    minimum: u32,
    maximum: u32,
    bytes: u64,
    current: u32,
}
impl Counts {
    fn commit(&mut self, first: bool) {
        self.minimum = if first {
            self.current
        } else {
            self.minimum.min(self.current)
        };
        self.maximum = self.maximum.max(self.current);
        self.total = self.total.saturating_add(self.current);
        self.current = 0;
    }
    fn encode(self, d: &mut [u8], at: usize, mean: usize, periods: u32) {
        put(d, at, self.total);
        put(d, at + 4, self.minimum);
        put(d, at + 8, self.maximum);
        put(d, at + 12, self.total.checked_div(periods).unwrap_or(0));
        put(
            d,
            mean,
            self.bytes.checked_div(u64::from(self.total)).unwrap_or(0) as u32,
        );
    }
}
#[derive(Default, Debug, Clone, Copy)]
struct Counters {
    tx: Counts,
    rx: Counts,
    periods: u32,
    early: u32,
    duration: u64,
}

/// One accepted individual target wake time schedule.
#[derive(Debug, Clone, Copy)]
pub struct WakeSession {
    /// Station interface.
    pub interface: u8,
    /// AP-assigned multi-link ID or 255 on a single-link station.
    pub link: u8,
    /// Negotiated duration, in microseconds.
    pub duration: u32,
    /// Negotiated interval, in microseconds.
    pub interval: u32,
    /// Firmware has suspended the agreement.
    pub suspended: bool,
    peer: [u8; 6],
    flow: u8,
    counters: Counters,
}
/// Optional station firmware with explicit simulated service periods.
#[derive(Debug)]
pub struct TargetWake {
    /// Device and peer capability words.
    pub features: [u16; 2],
    /// Min/max duration, min/max interval, in microseconds.
    pub range: [u32; 4],
    /// Fail the next negotiation through a firmware event.
    pub reject: Option<(u8, i32)>,
    /// Slots keyed by firmware configuration ID.
    sessions: BTreeMap<u8, WakeSession>,
    active: Option<u8>,
}

fn put(data: &mut [u8], at: usize, n: u32) {
    data[at..at + 4].copy_from_slice(&n.to_le_bytes());
}
fn record(version: u8, len: u8) -> Vec<u8> {
    let mut b = vec![0; usize::from(len)];
    b[0] = version;
    b[2] = len - 4;
    b
}

impl TargetWake {
    /// Create a synthetic associated-peer capability profile.
    pub fn new(features: [u16; 2], range: [u32; 4]) -> Self {
        Self {
            features,
            range,
            sessions: BTreeMap::new(),
            active: None,
            reject: None,
        }
    }
    pub(super) fn reset(&mut self) {
        self.sessions.clear();
        self.active = None;
        self.reject = None;
    }
    pub(super) fn leave(&mut self, interface: u8) {
        self.sessions.retain(|_, s| s.interface != interface);
        self.active = self.active.filter(|id| self.sessions.contains_key(id));
    }
    /// Current agreement for a configuration ID.
    pub fn session(&self, id: u8) -> Option<&WakeSession> {
        self.sessions.get(&id)
    }
    /// Start counting DMA packets in this agreement's service period.
    pub fn begin_period(&mut self, id: u8) -> bool {
        if self.active.is_some() || self.sessions.get(&id).is_none_or(|s| s.suspended) {
            return false;
        }
        self.active = Some(id);
        true
    }
    /// Close the service period. Supply an EOSP duration in microseconds
    /// for a period ended early by the peer.
    pub fn end_period(&mut self, early: Option<u32>) -> bool {
        let Some(id) = self.active.take() else {
            return false;
        };
        let Some(s) = self.sessions.get_mut(&id) else {
            return false;
        };
        let c = &mut s.counters;
        c.tx.commit(c.periods == 0);
        c.rx.commit(c.periods == 0);
        c.periods = c.periods.saturating_add(1);
        if let Some(duration) = early {
            c.duration = c.duration.saturating_add(u64::from(duration));
            c.early = c.early.saturating_add(1);
        }
        true
    }
    pub(crate) fn account(&mut self, interface: u8, frame: &[u8], rx: bool) {
        if frame.first().is_none_or(|b| b & 1 != 0) {
            return;
        }
        if let Some(s) = self.active.and_then(|id| self.sessions.get_mut(&id))
            && s.interface == interface
        {
            let c = if rx {
                &mut s.counters.rx
            } else {
                &mut s.counters.tx
            };
            c.current = c.current.saturating_add(1);
            c.bytes = c.bytes.saturating_add(frame.len() as u64);
        }
    }
    fn statistics(&mut self, interface: u8, body: &[u8]) -> Reply {
        let id = body[10];
        let s = self.sessions.get_mut(&id).ok_or(-30i16)?;
        if s.interface != interface || body[14..16] != [255; 2] || body.u16_at(12) > 1 {
            return Err(-2);
        }
        if self.active == Some(id) {
            return Err(-16);
        }
        let mut out = record(2, 84);
        out[4] = 1;
        let d = &mut out[8..];
        d[0] = 2;
        d[2] = 72;
        d[4..10].copy_from_slice(&s.peer);
        d[10] = s.flow;
        d[11] = 3;
        d[12] = id;
        d[13] = s.link;
        let c = &mut s.counters;
        put(d, 16, c.periods);
        c.tx.encode(d, 20, 60, c.periods);
        c.rx.encode(d, 40, 64, c.periods);
        put(
            d,
            68,
            c.duration.checked_div(u64::from(c.early)).unwrap_or(0) as u32,
        );
        put(d, 72, c.early);
        if body[12] == 1 {
            *c = Counters::default();
        }
        Ok(out)
    }
    fn setup(&mut self, s: &mut Station, interface: u8, link: u8, body: &[u8]) -> Reply {
        let peer = s.association(interface).as_ref().ok_or(-17i16)?.peer;
        let interval = body.u32_at(32);
        let duration = body.u32_at(28);
        let [dmin, dmax, imin, imax] = self.range;
        if self.features[0] & 1 == 0 || self.features[1] & 2 == 0 {
            return Err(-23);
        }
        if body[16] != 0
            || body[52..60] != [255; 8]
            || duration > interval
            || !(body.u32_at(44)..=body.u32_at(48)).contains(&duration)
            || !(body.u32_at(40)..=body.u32_at(36)).contains(&interval)
            || body.u32_at(44) < dmin
            || body.u32_at(48) > dmax
            || body.u32_at(40) < imin
            || body.u32_at(36) > imax
        {
            return Err(-2);
        }
        let fresh = body[17] == 255;
        let id = if fresh {
            (1..=4)
                .find(|n| !self.sessions.contains_key(n))
                .ok_or(-22i16)?
        } else {
            let prior = self.sessions.get(&body[17]).ok_or(-30i16)?;
            if prior.interface != interface || prior.link != link || self.active == Some(body[17]) {
                return Err(-16);
            }
            body[17]
        };
        let mut descriptor = [0; 36];
        descriptor[0] = 4;
        descriptor[1] = 3;
        descriptor[2] = id - 1;
        descriptor[3] = 255;
        put(&mut descriptor, 8, 1);
        put(&mut descriptor, 12, 2);
        put(&mut descriptor, 16, duration);
        put(&mut descriptor, 20, interval);
        put(&mut descriptor, 28, body.u32_at(36));
        descriptor[33] = if fresh { 3 } else { 7 };
        let (reason, status) = self.reject.take().unwrap_or((0, 0));
        if status == 0 {
            self.sessions.insert(
                id,
                WakeSession {
                    interface,
                    link,
                    duration,
                    interval,
                    suspended: false,
                    peer,
                    flow: id - 1,
                    counters: Counters::default(),
                },
            );
        }
        s.wake_event(interface, 1, [7, reason, id, link], status, &descriptor);
        Ok(vec![])
    }
    fn change(&mut self, s: &mut Station, interface: u8, op: u8, body: &[u8]) -> Reply {
        let id = body[if op == 2 { 17 } else { 10 }];
        let schedule = self.sessions.get(&id).copied().ok_or(-30i16)?;
        if schedule.interface != interface || self.active == Some(id) {
            return Err(-16);
        }
        let (reason, status) = self.reject.take().unwrap_or((0, 0));
        let meta = [reason, id, schedule.link, 0];
        if op == 2 {
            if body[10..14] != [0, 255, 255, 0] {
                return Err(-2);
            }
            if status == 0 {
                self.sessions.remove(&id);
            }
            s.wake_event(interface, 2, meta, status, &[0, schedule.flow, 255, 0]);
        } else {
            let resume = body[12] == 2;
            if !matches!(body[12], 0 | 2)
                || body[13] != 255
                || body.u32_at(20) != if resume { 1000 } else { 0 }
                || schedule.suspended != resume
            {
                return Err(-2);
            }
            if status == 0 {
                self.sessions.get_mut(&id).ok_or(-30i16)?.suspended = !resume;
            }
            let mut desc = body[12..28].to_vec();
            desc[1] = schedule.flow;
            s.wake_event(interface, 3, meta, status, &desc);
        }
        Ok(vec![])
    }

    fn command(
        &mut self,
        s: &mut Station,
        interface: u8,
        index: Option<u8>,
        set: bool,
        bytes: &[u8],
    ) -> Reply {
        if bytes.len() < 8 {
            return Err(-2);
        }
        let op = bytes.u16_at(0);
        let len = usize::from(bytes.u16_at(2));
        let end = 4 + len.next_multiple_of(4);
        if bytes.len() < end
            || (set && bytes.len() != end)
            || bytes[4 + len..].iter().any(|b| *b != 0)
            || bytes.u16_at(4) != u16::from(!set)
            || usize::from(bytes.u16_at(6)) + 4 != len
            || (index.is_some() && op != 11)
        {
            return Err(-2);
        }
        let body = &bytes[4..4 + len];
        match (set, op, len) {
            (false, 9, 12) => {
                let mut out = record(1, 8);
                out[4..6].copy_from_slice(&self.features[0].to_le_bytes());
                out[6..8].copy_from_slice(&self.features[1].to_le_bytes());
                Ok(out)
            }
            (false, 13, 28) => {
                let mut out = record(1, 20);
                for (i, v) in self.range.iter().enumerate() {
                    put(&mut out, 4 + i * 4, *v);
                }
                Ok(out)
            }
            (false, 5, 24) => self.statistics(interface, body),
            (true, 11, 60) => {
                let link = s
                    .multi_link
                    .as_ref()
                    .and_then(|m| m.wake_link(interface, index.unwrap_or(0)));
                if index.is_some() && (link.is_none() || index == Some(0)) {
                    return Err(-2);
                }
                self.setup(s, interface, link.unwrap_or(255), body)
            }
            (true, 2, 18) | (true, 3, 44) => self.change(s, interface, op as u8, body),
            _ => Err(-2),
        }
    }
}

impl Station {
    pub(super) fn twt_command(
        &mut self,
        interface: u8,
        index: Option<u8>,
        set: bool,
        data: &[u8],
    ) -> Reply {
        let mut engine = self.twt.take().ok_or(-23i16)?;
        let result = engine.command(self, interface, index, set, data);
        self.twt = Some(engine);
        result
    }
    fn wake_event(&mut self, interface: u8, kind: u8, meta: [u8; 4], status: i32, desc: &[u8]) {
        let mut out = record(0, 20 + desc.len() as u8);
        out[4] = kind;
        out[10] = out[2] - 8;
        out[12..16].copy_from_slice(&meta);
        out[16..20].copy_from_slice(&status.to_le_bytes());
        out[20..].copy_from_slice(desc);
        self.emit(interface, 195, 0, 0, [0; 6], &out);
    }
    /// End an agreement from firmware, independent of host commands.
    pub fn end_twt(&mut self, id: u8, reason: u8) -> bool {
        let Some(engine) = self.twt.as_mut() else {
            return false;
        };
        let Some(g) = engine.sessions.remove(&id) else {
            return false;
        };
        if engine.active == Some(id) {
            engine.active = None;
        }
        self.wake_event(
            g.interface,
            2,
            [reason, id, g.link, 0],
            0,
            &[0, g.flow, 255, 0],
        );
        true
    }
}
