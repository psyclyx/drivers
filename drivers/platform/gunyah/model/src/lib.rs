//! A Gunyah hypervisor with its resource manager, and one more machine.
//!
//! The machine under test is number 3. The model decodes requests by the
//! structs of gh_rm_drv_private.h and keeps track of who has which memory.
//! Error numbers of the resource manager are not in the sources, so the
//! ones of the model mean nothing.
#![forbid(unsafe_code)]
use core::cell::Cell;
use gunyah::Hypervisor;
use hw::{Instant, time::us};
use sim::{Ctx, Device, Sim, Width};
use std::{
    collections::{BTreeMap, VecDeque},
    rc::Rc,
};

/// The machine under test.
pub const SELF: u16 = 3;
/// The other machine.
pub const PEER: u16 = 0x2d;
/// Queue to the resource manager.
pub const RM_SEND: u64 = 0x10;
/// Queue from the resource manager.
pub const RM_RECEIVE: u64 = 0x11;
/// Memory answers to the other machine.
pub const MEM_SEND: u64 = 0x20;
/// Memory requests of the other machine.
pub const MEM_RECEIVE: u64 = 0x21;
/// Doorbell that this machine rings.
pub const BELL_SEND: u64 = 0x30;
/// The other end of it.
pub const BELL_RECEIVE: u64 = 0x31;
/// A bad request.
pub const BAD: u32 = 1;
const DEPTH: usize = 8;
const PART: usize = 232;

/// Memory between machines.
#[derive(Clone, Debug, Default)]
pub struct Memory {
    /// 0 donated, 1 lent, 2 shared.
    pub how: u8,
    /// Name.
    pub label: u32,
    /// Machine and rights.
    pub access: Vec<(u16, u8)>,
    /// Address and size.
    pub ranges: Vec<(u64, u64)>,
    /// All ranges are there.
    pub complete: bool,
    /// The receiver maps it.
    pub accepted: bool,
    told: usize,
}
/// The hypervisor and all other machines.
#[derive(Debug)]
pub struct Model {
    now: Instant,
    inbox: VecDeque<(Instant, Vec<u8>)>,
    outbox: VecDeque<Vec<u8>>,
    parts: Option<(u32, u16, u8, Vec<u8>)>,
    handle: u32,
    /// Memory that this machine gave away.
    pub given: BTreeMap<u32, Memory>,
    /// Memory for this machine.
    pub offered: BTreeMap<u32, Memory>,
    /// Interrupts, with their label and whether they are in use.
    pub irqs: BTreeMap<u32, (u32, bool)>,
    /// Machines with their stage and other states.
    pub machines: BTreeMap<u16, [u8; 4]>,
    /// Finished requests.
    pub requests: Vec<(u32, Vec<u8>)>,
    /// Refuse requests with this number.
    pub refuse: Option<(u32, u32)>,
    /// Do not answer requests with this number.
    pub ignore: Option<u32>,
    /// The resource manager does not read its queue.
    pub stuck: bool,
    /// Ranges in one reply to an accept.
    pub batch: usize,
    /// Messages out of order.
    pub violations: u32,
    /// Flags on the doorbell with their two masks.
    pub bell: [u64; 3],
    /// Interrupts of the doorbell.
    pub rings: u32,
    /// Requests of the other machine.
    pub asks: VecDeque<Vec<u8>>,
    /// Answers to the other machine.
    pub answers: Vec<Vec<u8>>,
    /// The other machine reads its answers.
    pub reads: bool,
    /// Thresholds of the queues by function.
    pub limits: BTreeMap<u16, [u64; 4]>,
}
impl Default for Model {
    fn default() -> Self {
        Self {
            now: Instant::ZERO,
            inbox: VecDeque::new(),
            outbox: VecDeque::new(),
            parts: None,
            handle: 0x100,
            given: BTreeMap::new(),
            offered: BTreeMap::new(),
            irqs: BTreeMap::new(),
            machines: BTreeMap::from([(SELF, [3, 4, 0, 0])]),
            requests: vec![],
            refuse: None,
            ignore: None,
            stuck: false,
            batch: 2,
            violations: 0,
            bell: [0, u64::MAX, 0],
            rings: 0,
            asks: VecDeque::new(),
            answers: vec![],
            reads: true,
            limits: BTreeMap::new(),
        }
    }
}
fn half(b: &[u8], at: usize) -> u16 {
    u16::from_le_bytes([b[at], b[at + 1]])
}
fn word(b: &[u8], at: usize) -> u32 {
    u32::from(half(b, at)) | u32::from(half(b, at + 2)) << 16
}
fn long(b: &[u8], at: usize) -> u64 {
    u64::from(word(b, at)) | u64::from(word(b, at + 4)) << 32
}
fn words(v: &[u32]) -> Vec<u8> {
    v.iter().flat_map(|w| w.to_le_bytes()).collect()
}
// The access, range and attribute lists behind `at`, if they end the message.
type Lists = (Vec<(u16, u8)>, Vec<(u64, u64)>);
fn lists(b: &[u8], mut at: usize, access: bool, attributes: bool) -> Option<Lists> {
    let mut grants = vec![];
    if access {
        let n = word(b.get(..at + 4)?, at) as usize;
        for e in b.get(at + 4..at + 4 + n * 4)?.as_chunks::<4>().0 {
            grants.push((half(e, 0), e[2]));
        }
        at += 4 + n * 4;
    }
    let n = usize::from(half(b.get(..at + 4)?, at));
    let entries = b.get(at + 4..at + 4 + n * 16)?.as_chunks::<16>().0;
    let ranges = entries.iter().map(|e| (long(e, 0), long(e, 8))).collect();
    at += 4 + n * 16;
    if attributes {
        at += 4 + usize::from(half(b.get(..at + 4)?, at)) * 4;
    }
    (at == b.len()).then_some((grants, ranges))
}
type Answer = Result<Vec<u8>, u32>;
impl Model {
    /// Queue a message as it is.
    pub fn raw(&mut self, message: &[u8]) {
        self.outbox.push_back(message.to_vec());
    }
    /// Send a payload in as many parts as it needs. `kind` is 2 for a reply
    /// and 3 for an event.
    pub fn send(&mut self, kind: u8, sequence: u16, id: u32, payload: &[u8]) {
        let more = payload.len().div_ceil(PART).max(1) - 1;
        for i in 0..=more {
            let rest = &payload[i * PART..];
            let kind = if i == 0 { kind } else { 0 };
            let mut m = vec![0x21, kind | (more as u8) << 2];
            m.extend(sequence.to_le_bytes());
            m.extend(id.to_le_bytes());
            m.extend(&rest[..rest.len().min(PART)]);
            self.outbox.push_back(m);
        }
    }
    /// Report an event.
    pub fn event(&mut self, id: u32, payload: &[u8]) {
        self.send(3, 0, id, payload);
    }
    /// The other machine offers memory to this one.
    pub fn offer(&mut self, how: u8, label: u32, ranges: &[(u64, u64)]) -> u32 {
        let handle = self.next();
        let mut b = words(&[handle, u32::from(how) << 8, u32::from(PEER), label, 8, 1]);
        b.extend(words(&[u32::from(SELF) | 6 << 16, ranges.len() as u32]));
        for r in ranges {
            b.extend(r.1.to_le_bytes());
        }
        b.extend([0; 4]);
        self.event(0x5110_0011, &b);
        let m = Memory {
            how,
            label,
            access: vec![(SELF, 6)],
            ranges: ranges.to_vec(),
            complete: true,
            ..Memory::default()
        };
        self.offered.insert(handle, m);
        handle
    }
    /// The other machine maps or unmaps memory of this one.
    pub fn use_memory(&mut self, handle: u32, accept: bool) {
        let m = self.given.get_mut(&handle).expect("no such memory");
        assert!(m.complete && m.accepted != accept);
        m.accepted = accept;
        let id = if accept { 0x5110_0013 } else { 0x5110_0012 };
        self.event(id, &words(&[handle, u32::from(PEER), 8]));
    }
    /// Whether this machine can still touch an address.
    pub fn owns(&self, address: u64) -> bool {
        !self
            .given
            .values()
            .any(|m| m.how < 2 && m.ranges.iter().any(|r| (r.0..r.0 + r.1).contains(&address)))
    }
    const fn next(&mut self) -> u32 {
        self.handle += 1;
        self.handle
    }
    // Everything the resource manager does until now.
    fn advance(&mut self, now: Instant) {
        self.now = now;
        while !self.stuck && self.inbox.front().is_some_and(|m| m.0 <= now) {
            let (_, m) = self.inbox.pop_front().unwrap();
            self.message(&m);
        }
    }
    fn message(&mut self, m: &[u8]) {
        let (more, sequence, id) = (m[1] >> 2, half(m, 2), word(m, 4));
        let mut body = m[8..].to_vec();
        let left = match (m[1] & 3, self.parts.take()) {
            (1, None) => more,
            (0, Some((i, s, left, mut all))) if (i, s) == (id, sequence) => {
                all.append(&mut body);
                body = all;
                left - 1
            }
            _ => {
                self.violations += 1;
                return;
            }
        };
        if left > 0 {
            self.parts = Some((id, sequence, left, body));
            return;
        }
        self.requests.push((id, body.clone()));
        if self.ignore == Some(id) {
            return;
        }
        let answer = match self.refuse {
            Some((i, code)) if i == id => Err(code),
            _ => self.serve(id, &body),
        };
        let (code, payload) = match answer {
            Ok(p) => (0u32, p),
            Err(code) => (code, vec![]),
        };
        // Only the first part has an error word.
        let mut all = code.to_le_bytes().to_vec();
        all.extend(payload);
        self.send(2, sequence, id, &all);
    }
    fn serve(&mut self, id: u32, b: &[u8]) -> Answer {
        match id >> 16 {
            0x5100 => self.memory(id & 0xffff, b),
            0x5600 if id & 0xf0 == 0x50 => self.interrupt(id & 0xf, b),
            0x5600 => self.machine(id & 0xffff, b),
            _ => Err(BAD),
        }
    }
    fn memory(&mut self, call: u32, b: &[u8]) -> Answer {
        match call {
            0x10 | 0x12 | 0x13 => {
                let (access, ranges) = lists(b, 8, true, true).ok_or(BAD)?;
                let handle = self.next();
                let m = Memory {
                    how: [0, 0, 1, 2][(call - 0x10) as usize],
                    label: word(b, 4),
                    access,
                    ranges,
                    complete: b[2] & 2 == 0,
                    ..Memory::default()
                };
                self.given.insert(handle, m);
                Ok(words(&[handle]))
            }
            0x18 => {
                let ranges = lists(b, 8, false, false).ok_or(BAD)?.1;
                let m = self.given.get_mut(&word(b, 0)).ok_or(BAD)?;
                if m.complete {
                    return Err(BAD);
                }
                m.ranges.extend(ranges);
                m.complete = b[4] & 1 != 0;
                Ok(vec![])
            }
            0x15 => match self.given.get(&word(b, 0)) {
                Some(m) if !m.accepted => {
                    self.given.remove(&word(b, 0));
                    Ok(vec![])
                }
                _ => Err(BAD),
            },
            0x14 => {
                let m = self.offered.get_mut(&word(b, 0)).ok_or(BAD)?;
                m.accepted = false;
                m.told = 0;
                Ok(vec![])
            }
            0x17 => Ok(vec![]),
            0x1a => {
                let (access, ranges) = lists(b, 8, true, true).ok_or(BAD)?;
                let mut all = self.given.iter();
                let found = all.find(|(_, m)| m.access == access && m.ranges == ranges);
                found.map(|(h, _)| words(&[*h])).ok_or(BAD)
            }
            0x11 => self.accept(b),
            _ => Err(BAD),
        }
    }
    fn accept(&mut self, b: &[u8]) -> Answer {
        let (access, ranges) = lists(b, 12, true, true).ok_or(BAD)?;
        let m = self.offered.get_mut(&word(b, 0)).ok_or(BAD)?;
        let flags = b[6];
        if b[5] != m.how
            || flags & 4 != 0 && word(b, 8) != m.label
            || flags & 2 != 0 && access != m.access
        {
            return Err(BAD);
        }
        let done = flags & 0x80 != 0;
        if !ranges.is_empty() {
            m.accepted = done;
            return Ok(vec![]);
        }
        let batch = if flags & 0x10 != 0 { 1 } else { self.batch };
        let part: Vec<_> = m.ranges.iter().skip(m.told).take(batch).collect();
        m.told += part.len();
        m.accepted = done;
        let more = m.told < m.ranges.len() && flags & 0x10 == 0;
        let mut reply = words(&[part.len() as u32 | u32::from(more) << 16]);
        for (base, size) in part {
            reply.extend(base.to_le_bytes());
            reply.extend(size.to_le_bytes());
        }
        Ok(reply)
    }
    fn interrupt(&mut self, call: u32, b: &[u8]) -> Answer {
        if call == 1 {
            let handle = self.next();
            self.irqs.insert(handle, (word(b, 8), false));
            return Ok(words(&[handle]));
        }
        let handle = word(b, 0);
        let irq = self.irqs.get_mut(&handle).ok_or(BAD)?;
        match call {
            0 => {
                irq.1 = true;
                match word(b, 4) {
                    u32::MAX => Ok(words(&[0x50])),
                    _ => Ok(vec![]),
                }
            }
            2 => {
                irq.1 = false;
                Ok(vec![])
            }
            3 if !irq.1 => {
                self.irqs.remove(&handle);
                Ok(vec![])
            }
            4 => Ok(vec![]),
            _ => Err(BAD),
        }
    }
    fn machine(&mut self, call: u32, b: &[u8]) -> Answer {
        let status = |vmid: u16, s: [u8; 4]| {
            let mut e = words(&[u32::from(vmid)]);
            e.extend(s);
            e
        };
        if call == 0x24 {
            return if b.is_empty() {
                Ok(words(&[u32::from(SELF)]))
            } else {
                Err(BAD)
            };
        }
        if call == 0x80 {
            self.machines.insert(SELF, b.try_into().map_err(|_| BAD)?);
            return Ok(vec![]);
        }
        let vmid = half(b, 0);
        if call == 1 {
            let new = if vmid == 0 { PEER } else { vmid };
            if self.machines.contains_key(&new) {
                return Err(BAD);
            }
            self.machines.insert(new, [0; 4]);
            return Ok(if vmid == 0 {
                words(&[u32::from(new)])
            } else {
                vec![]
            });
        }
        let m = self.machines.get_mut(&vmid).ok_or(BAD)?;
        // Each call needs the stage before it.
        let next = match (call, m[0]) {
            (0x17, _) => return Ok(m.to_vec()),
            (0x20, _) => {
                let mut all = words(&[2]);
                let kinds = [(2, MEM_SEND, 0x41), (3, MEM_RECEIVE, 0x42)];
                for (kind, capability, virq) in kinds {
                    let (kind, capability) = (kind | u32::from(PEER) << 16, capability as u32);
                    all.extend(words(&[kind, 7, 1, capability, 0, 0, virq, 0, 0, 0, 0]));
                }
                return Ok(all);
            }
            (9, 0) if self.given.contains_key(&word(b, 4)) => 5,
            (0xa, 5) => 6,
            (0xb, 6) => 2,
            (4, 2) => 3,
            (5, 3) => 9,
            (6, 9) => 11,
            (2, 0 | 11) => {
                self.machines.remove(&vmid);
                return Ok(vec![]);
            }
            _ => return Err(BAD),
        };
        m[0] = next;
        let event = status(vmid, *m);
        self.event(0x5610_0008, &event);
        Ok(vec![])
    }
    fn call(&mut self, function: u16, [capability, a, b, _]: [u64; 4]) -> [u64; 4] {
        let fail = |code: i32| [u64::from(code.cast_unsigned()), 0, 0, 0];
        match (function, capability) {
            (0x6000, _) => [0x1000_8001, 0xff, 0, 0],
            (0x6012, BELL_SEND) => {
                let old = self.bell[0];
                self.bell[0] |= a;
                if a & self.bell[1] != 0 {
                    self.rings += 1;
                    self.bell[0] &= !self.bell[2];
                }
                [0, old, 0, 0]
            }
            (0x6013, BELL_RECEIVE) => {
                let old = self.bell[0];
                self.bell[0] &= !a;
                [0, old, 0, 0]
            }
            (0x6014, BELL_RECEIVE) => {
                self.bell = [0, u64::MAX, 0];
                [0; 4]
            }
            (0x6015, BELL_RECEIVE) => {
                self.bell[1..].copy_from_slice(&[a, b]);
                [0; 4]
            }
            (0x601d, RM_SEND) => {
                self.inbox.clear();
                [0; 4]
            }
            (0x601f, RM_SEND) | (0x6020, RM_RECEIVE) => {
                self.limits.insert(function, [capability, a, b, 0]);
                [0; 4]
            }
            // GH_ERROR_CSPACE_WRONG_OBJ_TYPE, _CAP_NULL and _UNIMPLEMENTED.
            (0x6012..=0x6020, RM_SEND..=BELL_RECEIVE) => fail(52),
            (0x6012..=0x6020, _) => fail(50),
            _ => fail(-1),
        }
    }
    fn push(&mut self, capability: u64, data: &[u8]) -> [u64; 2] {
        // GH_ERROR_MSGQUEUE_FULL.
        let full = [61, 0];
        match capability {
            RM_SEND => {
                if self.inbox.len() == DEPTH {
                    return full;
                }
                let last = self.inbox.back().map_or(self.now, |m| m.0.max(self.now));
                self.inbox.push_back((last + us(20), data.to_vec()));
                [0, u64::from(self.inbox.len() < DEPTH)]
            }
            MEM_SEND if self.reads => {
                self.answers.push(data.to_vec());
                [0, 1]
            }
            MEM_SEND => full,
            _ => [52, 0],
        }
    }
    fn pull(&mut self, capability: u64, data: &mut [u8]) -> [u64; 3] {
        let queue = match capability {
            RM_RECEIVE => &mut self.outbox,
            MEM_RECEIVE => &mut self.asks,
            _ => return [52, 0, 0],
        };
        // GH_ERROR_MSGQUEUE_EMPTY.
        let Some(m) = queue.pop_front() else {
            return [60, 0, 0];
        };
        // A hypervisor that writes less than it says.
        let n = m.len().min(data.len());
        data[..n].copy_from_slice(&m[..n]);
        [0, m.len() as u64, u64::from(!queue.is_empty())]
    }
}
impl Device for Model {
    fn mmio_read(&mut self, _: &mut Ctx, _: usize, _: Width) -> u64 {
        0
    }
    fn mmio_write(&mut self, _: &mut Ctx, _: usize, _: Width, _: u64) {}
}
/// The hypervisor port of the machine under test.
#[derive(Clone)]
pub struct Port {
    sim: Sim<Model>,
    calls: Rc<Cell<usize>>,
    left: Rc<Cell<usize>>,
}
impl Port {
    /// A port that works.
    pub fn new(sim: &Sim<Model>) -> Self {
        Self::cut(sim, usize::MAX)
    }
    /// A port whose capabilities are all revoked after some calls.
    pub fn cut(sim: &Sim<Model>, left: usize) -> Self {
        Self {
            sim: sim.clone(),
            calls: Rc::default(),
            left: Rc::new(Cell::new(left)),
        }
    }
    /// Calls so far.
    pub fn calls(&self) -> usize {
        self.calls.get()
    }
    fn enter<R>(&self, f: impl FnOnce(&mut Model) -> R) -> Option<R> {
        self.left.set(self.left.get().checked_sub(1)?);
        self.calls.set(self.calls.get() + 1);
        Some(self.sim.with_device(|m, cx| {
            m.advance(cx.now());
            f(m)
        }))
    }
}
// GH_ERROR_CSPACE_CAP_REVOKED.
impl Hypervisor for Port {
    fn call(&self, function: u16, args: [u64; 4]) -> [u64; 4] {
        self.enter(|m| m.call(function, args))
            .unwrap_or([51, 0, 0, 0])
    }
    fn send(&self, function: u16, capability: u64, data: &[u8], flags: u64) -> [u64; 2] {
        assert_eq!((function, flags & !1), (0x601b, 0));
        self.enter(|m| m.push(capability, data)).unwrap_or([51, 0])
    }
    fn receive(&self, function: u16, capability: u64, data: &mut [u8]) -> [u64; 3] {
        assert_eq!(function, 0x601c);
        self.enter(|m| m.pull(capability, data))
            .unwrap_or([51, 0, 0])
    }
}
