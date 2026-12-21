//! Inbound message traversal and subscription ownership.
use crate::{
    Answer, Command, Compact, Error, Fault, Invalid, Lane, Result, Sensor, Unsupported,
    command::{answer, word},
    error::{LEASE, STATE, decode},
    wire::{Assembly, Call, Event, Frame, Key, Reply},
};
use flatbuffers::Tables;

/// Host lease for a live sampling ID. Use it only on the controller
/// that returned it. Every successful reconfiguration issues a new lease.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[must_use]
pub struct Subscription {
    instance: u64,
    lane: Lane,
    generation: u32,
    slot: usize,
    sensor: Sensor,
    id: u32,
    client: u64,
}
impl Subscription {
    /// Logical channel used for this reporter's last acknowledged request.
    pub const fn lane(self) -> Lane {
        self.lane
    }
    /// Firmware sampling identifier.
    pub const fn id(self) -> u32 {
        self.id
    }
    /// Application token.
    pub const fn client(self) -> u64 {
        self.client
    }
    /// Sensor bound to the reporter.
    pub const fn sensor(self) -> Sensor {
        self.sensor
    }
    /// Test all fields in a compact header that identify a reporter.
    pub const fn matches(self, packet: Compact<'_>) -> bool {
        self.id == packet.id
            && self.client as u32 == packet.client
            && self.sensor.kind == packet.kind as u32
    }
}
/// Backing storage for one simultaneously active reporter.
#[derive(Clone, Copy, Debug, Default)]
pub struct Slot(Option<Subscription>);
impl Slot {
    /// Empty storage for the caller's slot array.
    pub const fn new() -> Self {
        Self(None)
    }
    /// Currently held subscription.
    pub const fn active(&self) -> Option<Subscription> {
        self.0
    }
}
/// Inbound asynchronous traffic. The byte slices live for the callback.
#[derive(Clone, Copy, Debug)]
pub enum Notice<'a> {
    /// A sample matrix and its matching live subscription, if any.
    Samples(Option<Subscription>, Compact<'a>),
    /// Transport event.
    Event(Event<'a>),
    /// Firmware expects a host service response.
    Request(Call<'a>),
    /// Stale response, duplicate or unrelated key.
    Unmatched(Reply<'a>),
    /// Unknown outer message type and its raw contents.
    Other(u32, &'a [u8]),
}

#[derive(Clone, Copy)]
pub(crate) enum Effect {
    Parse,
    Raw,
    Stop(usize),
    Start(usize, Sensor, u64),
}
impl Effect {
    pub(crate) fn new(command: Command<'_>, slots: &[Slot]) -> Result<Self> {
        let live = |s: Subscription| match slots.get(s.slot).and_then(Slot::active) {
            Some(t) if t == s => Ok(s.slot),
            _ => Err(LEASE),
        };
        Ok(match command {
            Command::Start(sensor, cfg) => {
                let i = slots
                    .iter()
                    .position(|s| s.0.is_none())
                    .ok_or(Error::Invalid(Invalid::Full))?;
                Self::Start(i, sensor, cfg.client)
            }
            Command::Change(s, cfg) => Self::Start(live(s)?, s.sensor, cfg.client),
            Command::Stop(s) => Self::Stop(live(s)?),
            Command::Extension { .. } => Self::Raw,
            _ => Self::Parse,
        })
    }
}
#[derive(Clone, Copy)]
pub(crate) struct Pending {
    pub lane: Lane,
    pub key: Key,
    pub server: u32,
    pub effect: Effect,
    pub size: usize,
    pub sent: usize,
}
#[derive(Clone, Copy)]
pub(crate) enum Saved {
    Failure(Error),
    Data(Option<usize>),
    Sampling(Subscription),
    Ack,
}
impl Saved {
    pub(crate) fn answer(self, pending: Pending, dst: &[u8]) -> Result<Answer<'_>> {
        match self {
            Self::Failure(e) => Err(e),
            Self::Sampling(s) => Ok(Answer::Sampling(s)),
            Self::Ack => Ok(Answer::Ack),
            Self::Data(n) => {
                let payload = n.map(|n| &dst[..n]);
                match pending.effect {
                    Effect::Raw => Ok(Answer::Extension(payload)),
                    Effect::Parse => answer(pending.key.opcode, pending.server, payload),
                    _ => Err(STATE),
                }
            }
        }
    }
}

pub(crate) struct Receiver<'a, F> {
    pub instance: u64,
    pub pending: Option<Pending>,
    pub slots: &'a mut [Slot],
    pub destination: &'a mut [u8],
    pub saved: &'a mut Option<Saved>,
    pub notices: &'a mut F,
    pub uncertain: bool,
}
impl<F: FnMut(Notice<'_>)> Receiver<'_, F> {
    fn response(&mut self, r: Reply<'_>) -> Result<()> {
        let Some(p) = self
            .pending
            .filter(|p| p.key == r.key && self.saved.is_none())
        else {
            (self.notices)(Notice::Unmatched(r));
            return Ok(());
        };
        let saved = if r.status != 0 {
            Saved::Failure(Error::Device(Fault::Status(r.status)))
        } else {
            match p.effect {
                Effect::Start(slot, sensor, client) => {
                    // The hub has accepted the request. Losing the assigned ID now
                    // requires a channel reset before another reporter can be created.
                    self.uncertain = true;
                    let id = word(r.payload).map_err(|_| Error::Device(Fault::Sampling))?;
                    if self
                        .slots
                        .iter()
                        .filter_map(Slot::active)
                        .any(|s| s.slot != slot && s.id == id)
                    {
                        return Err(Error::Device(Fault::Sampling));
                    }
                    let s = Subscription {
                        instance: self.instance,
                        lane: p.lane,
                        generation: p.key.request,
                        slot,
                        sensor,
                        id,
                        client,
                    };
                    self.slots[slot] = Slot(Some(s));
                    self.uncertain = false;
                    Saved::Sampling(s)
                }
                Effect::Stop(slot) => {
                    self.slots[slot] = Slot::new();
                    Saved::Ack
                }
                Effect::Parse | Effect::Raw => match r.payload {
                    None => Saved::Data(None),
                    Some(bytes) => {
                        if let Some(dst) = self.destination.get_mut(..bytes.len()) {
                            dst.copy_from_slice(bytes);
                            Saved::Data(Some(bytes.len()))
                        } else {
                            Saved::Failure(Error::Device(Fault::Length(bytes.len())))
                        }
                    }
                },
            }
        };
        *self.saved = Some(saved);
        Ok(())
    }
    fn deliver(&mut self, frame: Frame<'_>) -> Result<()> {
        let event = match frame {
            Frame::Request(call) => Notice::Request(call),
            Frame::Response(reply) => return self.response(reply),
            Frame::Event(event) => Notice::Event(event),
            Frame::Other(tag, data) => Notice::Other(tag, data),
            Frame::Compact(matrix) => {
                let owner = self
                    .slots
                    .iter()
                    .filter_map(Slot::active)
                    .find(|s| s.matches(matrix));
                Notice::Samples(owner, matrix)
            }
            Frame::Fragment(_) => return Err(Error::Unsupported(Unsupported::Nested)),
            Frame::Batch(_) => return Err(STATE),
        };
        (self.notices)(event);
        Ok(())
    }
    pub(crate) fn receive(
        &mut self,
        assembly: &mut Assembly<'_>,
        packet: &[u8],
        mut budget: u16,
    ) -> Result<()> {
        let mut outer = Walk::new(packet);
        while let Some(frame) = outer.next(&mut budget)? {
            if let Frame::Fragment(part) = frame {
                if let Some(bytes) = assembly.append(part)? {
                    let mut joined = Walk::new(bytes);
                    while let Some(message) = joined.next(&mut budget)? {
                        self.deliver(message)?;
                    }
                }
            } else {
                self.deliver(frame)?;
            }
        }
        Ok(())
    }
}

/// Batches may reference a single child many times. Bound both the
/// explicit stack and the total number of visited messages.
pub const MAX_DEPTH: usize = 4;
struct Walk<'a> {
    first: Option<&'a [u8]>,
    stack: [Option<(Tables<'a>, usize)>; MAX_DEPTH],
    depth: usize,
}
impl<'a> Walk<'a> {
    const fn new(src: &'a [u8]) -> Self {
        Self {
            first: Some(src),
            stack: [None; MAX_DEPTH],
            depth: 0,
        }
    }
    fn next(&mut self, budget: &mut u16) -> Result<Option<Frame<'a>>> {
        const LIMIT: Error = Error::Device(Fault::Budget);
        loop {
            let bytes = if let Some(src) = self.first.take() {
                src
            } else if self.depth == 0 {
                return Ok(None);
            } else {
                let top = &mut self.stack[self.depth - 1];
                let (entries, index) = top.as_mut().ok_or(STATE)?;
                if *index == entries.len() {
                    *top = None;
                    self.depth -= 1;
                    continue;
                }
                let entry = entries.get(*index).map_err(decode)?;
                *index += 1;
                entry.required_bytes(0).map_err(decode)?
            };
            *budget = budget.checked_sub(1).ok_or(LIMIT)?;
            match Frame::parse(bytes)? {
                Frame::Batch(tables) => {
                    *self.stack.get_mut(self.depth).ok_or(LIMIT)? = Some((tables, 0));
                    self.depth += 1;
                }
                other => return Ok(Some(other)),
            }
        }
    }
}
