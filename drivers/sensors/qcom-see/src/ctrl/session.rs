//! Request correlation and per-SUID commit rules. The direct protocols
//! have no transaction ID. They require one ordered outstanding request.
use super::{
    Effect, Error, Event, Fault, Incoming, Link, Notice, Operation, Outcome, Result, Slot, State,
    Step, Suid, Ticket,
};
use crate::{
    error::{BUSY, SEQUENCE, STATE, STORAGE, STREAM},
    event,
    wire::Reply,
};
use hw::{Diag, lifecycle::enter};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Drain {
    Idle,
    Pending,
    Rejected(u32),
}
pub(super) struct Session<'a> {
    pub state: State,
    pub slots: &'a mut [Slot],
    pub pending: Option<Operation>,
    pub interrupted: Option<Operation>,
    pub directory: u64,
    pub discovery: Option<u64>,
    pub client: Option<u64>,
    bound: bool,
    pub link: Option<Link>,
}
impl<'a> Session<'a> {
    pub(super) fn new(slots: &'a mut [Slot]) -> Self {
        slots.fill(Slot::EMPTY);
        Self {
            state: State::Attached,
            slots,
            pending: None,
            interrupted: None,
            directory: 0,
            discovery: None,
            client: None,
            bound: false,
            link: None,
        }
    }
    pub(super) fn slot(&self, suid: Suid) -> Option<Slot> {
        self.slots.iter().copied().find(|s| s.suid == Some(suid))
    }
    fn slot_mut(&mut self, suid: Suid) -> Result<&mut Slot> {
        self.slots
            .iter_mut()
            .find(|s| s.suid == Some(suid))
            .ok_or(STREAM)
    }
    pub(super) fn validate(&self, t: Ticket) -> Result<()> {
        let slot = self.slot(t.suid);
        match t.effect {
            Effect::Flush | Effect::Subscribe if slot.is_some_and(Slot::flushing) => Err(BUSY),
            Effect::Flush | Effect::Disable if slot.is_none() => Err(STREAM),
            Effect::Subscribe if slot.is_none() && self.slots.iter().all(|s| s.suid.is_some()) => {
                Err(STORAGE)
            }
            _ => Ok(()),
        }
    }
    pub(super) fn idle(&self) -> Result<()> {
        if self.state == State::Running {
            Ok(())
        } else if self.pending.is_some() {
            Err(BUSY)
        } else {
            Err(STATE)
        }
    }
    pub(super) fn stage<H: Diag + ?Sized>(&mut self, h: &H, op: Operation) {
        self.pending = Some(op);
        enter(h, &mut self.state, State::Sending);
    }
    pub(super) fn stopped<H: Diag + ?Sized>(&mut self, h: &H) {
        self.pending = None;
        self.interrupted = None;
        self.directory = self.directory.wrapping_add(1);
        self.discovery = None;
        self.client = None;
        self.bound = false;
        self.link = None;
        enter(h, &mut self.state, State::Stopped);
    }
    pub(super) fn fail<H: Diag + ?Sized>(&mut self, h: &H, err: Error) -> Error {
        self.lost(h);
        err
    }
    pub(super) fn lost<H: Diag + ?Sized>(&mut self, h: &H) {
        if self.state == State::Failed {
            return;
        }
        self.interrupted = self.pending.take();
        self.discovery = None;
        self.client = None;
        self.bound = false;
        self.link = None;
        self.slots.fill(Slot::EMPTY);
        enter(h, &mut self.state, State::Failed);
    }
    pub(super) fn published<H: Diag + ?Sized>(&mut self, h: &H) -> Result<Step> {
        match self.pending.ok_or(STATE)? {
            Operation::Disconnect => {
                self.stopped(h);
                return Ok(Step::Complete(Outcome::Disconnected));
            }
            Operation::Request(t) if t.effect == Effect::Flush => {
                // sns_std.proto permits a marker before the service ACK.
                self.slot_mut(t.suid)?.drain = Drain::Pending;
            }
            _ => {}
        }
        enter(h, &mut self.state, State::Waiting);
        Ok(Step::Sent)
    }
    fn stream_result(&mut self, t: Ticket, reply: Reply) -> Result<Outcome> {
        if let Err(e) = reply.check() {
            if t.effect == Effect::Flush {
                self.slot_mut(t.suid)?.drain = Drain::Idle;
            }
            return Err(e);
        }
        self.bound = true;
        if self.client.is_none() {
            self.client = reply.client;
        }
        match t.effect {
            Effect::Subscribe => {
                let i = self
                    .slots
                    .iter()
                    .position(|s| s.suid == Some(t.suid))
                    .or_else(|| self.slots.iter().position(|s| s.suid.is_none()))
                    .ok_or(SEQUENCE)?;
                self.slots[i] = Slot {
                    suid: Some(t.suid),
                    id: t.id,
                    drain: Drain::Idle,
                };
            }
            Effect::Disable => {
                *self.slot_mut(t.suid)? = Slot::EMPTY;
                if t.suid == Suid::DIRECTORY {
                    self.directory = self.directory.wrapping_add(1);
                }
            }
            Effect::Query | Effect::Flush => {}
        }
        Ok(Outcome::Accepted(t))
    }
    fn observe(&mut self, event: Event<'_>) {
        if event.suid == Suid::DIRECTORY && event.id == event::DISCOVERY {
            self.discovery.get_or_insert(event.timestamp);
        }
        if let Ok(s) = self.slot_mut(event.suid)
            && s.flushing()
        {
            match event.id {
                event::FLUSH => s.drain = Drain::Idle,
                event::ERROR => {
                    if let Ok(event::Data::Error(n)) = event.decode(event::Schema::Opaque)
                        && n != 0
                    {
                        s.drain = Drain::Rejected(n);
                    }
                }
                _ => {}
            }
        }
    }
    fn matches(&self, id: u64) -> bool {
        self.client.is_none_or(|client| client == id)
    }
    pub(super) fn dispatch<H: Diag + ?Sized>(
        &mut self,
        h: &H,
        msg: Incoming<'_>,
        notify: &mut impl FnMut(Notice<'_>),
    ) -> Result<Step> {
        let waiting = self.pending.filter(|_| self.state == State::Waiting);
        match msg {
            Incoming::Report(r) => {
                // A QMI client may first learn its ID from an indication when
                // delivery races the first acknowledgement. The port is peer-bound.
                let first = matches!(waiting,Some(Operation::Request(t)) if t.suid==r.batch.suid);
                if !self.matches(r.client) || (!self.bound && !first) {
                    notify(Notice::Foreign(msg));
                    return Ok(Step::Received);
                }
                self.client = Some(r.client);
                for event in r.batch.events() {
                    self.observe(event);
                    notify(Notice::Event(event));
                }
                return Ok(Step::Received);
            }
            Incoming::Reply(r) if r.client.is_some_and(|id| !self.matches(id)) => {
                notify(Notice::Foreign(msg));
                return Ok(Step::Received);
            }
            _ => {}
        }
        let outcome = match (waiting, msg) {
            (Some(Operation::Connect), Incoming::Connected(link)) => {
                if link.handle == 0 {
                    self.stopped(h);
                    return Err(Error::Device(Fault::Refused));
                }
                self.link = Some(link);
                self.bound = true;
                self.client = Some(u64::from(link.handle));
                Ok(Outcome::Connected(link))
            }
            (Some(Operation::Request(t)), Incoming::Reply(r)) if t.transaction == r.transaction => {
                self.stream_result(t, r)
            }
            (Some(Operation::Version(t)), Incoming::Version(v)) if t == v.transaction => {
                if v.status.is_ok() {
                    Ok(Outcome::Version(v.version))
                } else {
                    Err(Error::Device(Fault::Service(v.status.error)))
                }
            }
            // Older direct servers can answer an unknown version opcode with
            // SNS_STD_ERROR_NOT_SUPPORTED in an ordinary response.
            (Some(Operation::Version(None)), Incoming::Reply(r)) if r.transaction.is_none() => {
                Err(r.check().err().unwrap_or(SEQUENCE))
            }
            _ => {
                notify(Notice::Unmatched(msg));
                return Ok(Step::Received);
            }
        };
        self.pending = None;
        enter(h, &mut self.state, State::Running);
        outcome.map(Step::Complete)
    }
}
