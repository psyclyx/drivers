//! Shared-memory sensor direct reports, independent of the packet
//! client's event delivery mode. See Qualcomm sns_direct_channel.proto
//! and the Android SensorDirectChannel layout.
//!
//! The integration owns the authenticated service binding. [`Channel`]
//! prepares wire bytes and records an outstanding invocation. Associate
//! its [`Ticket`] with the service's own completion ID. On timeout preserve
//! both and resume. Never start a second create or reuse the mapping
//! after an uncertain outcome.
mod protocol;
mod ring;
use crate::{
    Error, Fault, Invalid, Result, Unsupported,
    error::{BUSY, REQUEST, SEQUENCE, STATE, STORAGE, STREAM},
};
use hw::{Barrier, BusAddr, Diag, DmaBuffer, Fence, lifecycle::enter};
pub use protocol::{Buffer, Change, Format, Id, LATENCY, Latency, RECORD, Stream, Token};
use ring::Cursor;
pub use ring::{Read, Report};

const MAPPING: Error = Error::Invalid(Invalid::Mapping);
const TICKET: Error = Error::Invalid(Invalid::Ticket);

/// Controller lifecycle.
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum State {
    /// Storage initialized before exposing it to firmware.
    Attached,
    /// One local command ready for RPC submission.
    Prepared,
    /// One RPC in flight, including after an interrupted wait.
    Waiting,
    /// Channel created, eligible for stream configuration.
    Open,
    /// Channel deleted or remote DMA confirmed quiescent.
    Stopped,
    /// Ambiguous service outcome, storage remains pinned.
    Failed,
}
hw::staged! {
    State {
        Attached => Attached,
        Prepared => Running,
        Waiting => Running,
        Open => Running,
        Stopped => Stopped,
        Failed => Failed,
    }
}

/// A local service invocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command<'a> {
    /// Create the configured shared channel.
    Create,
    /// Change streams or adjust their timestamps.
    Configure(Change<'a>),
    /// Delete an empty channel.
    Delete,
}
/// Operation at the bound direct service. Application handles and
/// method numbers are properties of that service binding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    /// Create a new shared channel.
    Create,
    /// Send a configuration to the opaque channel handle.
    Configure(u32),
    /// Delete the given channel handle.
    Delete(u32),
}
/// Host identity of one outstanding invocation on this channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    addr: BusAddr,
    fd: i32,
    serial: u64,
}
/// Inputs for the platform's direct service binding.
#[must_use]
#[derive(Debug, PartialEq, Eq)]
pub struct Invocation<'a> {
    /// Host correlation ticket. Keep it through completion.
    pub ticket: Ticket,
    /// Semantic operation and channel handle where applicable.
    pub method: Method,
    /// Encoded protobuf, empty on deletion.
    pub payload: &'a [u8],
}
/// Definitive remote response, separate from transport errors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reply {
    /// Channel handle returned by successful creation.
    Created(u32),
    /// Successful configuration or deletion.
    Accepted,
    /// Service rejected the command without changing ownership.
    Rejected(u32),
}
/// Current stream registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Registration {
    /// Firmware stream ID.
    pub id: Id,
    /// Android report metadata when present.
    pub token: Option<Token>,
}
/// Caller-owned registration storage.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Slot(Option<Registration>);
impl Slot {
    /// Unoccupied slot.
    pub const EMPTY: Self = Self(None);
}

#[derive(Clone, Copy)]
enum Effect {
    Create,
    Store(usize, Slot),
    Offset(i64),
    Delete,
}
#[derive(Clone, Copy)]
struct Pending {
    ticket: Ticket,
    effect: Effect,
}
/// One shared buffer and its independently managed streams. A successful
/// delete or externally confirmed DMA reset ends the remote lease.
#[must_use]
pub struct Channel<'a> {
    state: State,
    handle: Option<u32>,
    buffer: Buffer,
    addr: BusAddr,
    serial: u64,
    slots: &'a mut [Slot],
    pending: Option<Pending>,
    offset: i64,
    cursor: Cursor,
}
impl<'a> Channel<'a> {
    /// Prepare a dedicated, host-owned mapping. Clear every advertised
    /// byte and publish before registration with the DSP. Register
    /// this exact allocation with the declared file descriptor at
    /// offset zero. Keep it pinned until [`Self::can_unmap`] returns true.
    pub fn new(
        dma: &mut impl DmaBuffer,
        h: &(impl Barrier + ?Sized),
        buffer: Buffer,
        slots: &'a mut [Slot],
    ) -> Result<Self> {
        buffer.validate()?;
        let addr = dma.bus_addr();
        let len = buffer.bytes as usize;
        if dma.len() < len
            || addr.0.checked_add(u64::from(buffer.bytes)).is_none()
            || buffer.format == Format::Structured && !addr.0.is_multiple_of(8)
        {
            return Err(MAPPING);
        }
        if slots.is_empty() {
            return Err(STORAGE);
        }
        slots.fill(Slot::EMPTY);
        dma.zero(0, len);
        dma.sync_for_device(0, len);
        h.fence(Fence::DmaWrite);
        Ok(Self {
            state: State::Attached,
            handle: None,
            buffer,
            addr,
            serial: 0,
            slots,
            pending: None,
            offset: 0,
            cursor: Cursor::new(buffer.bytes),
        })
    }
    /// Lifecycle state. This controller cannot be reopened after deletion.
    pub const fn state(&self) -> State {
        self.state
    }
    /// Accepted remote handle, if known.
    pub const fn handle(&self) -> Option<u32> {
        self.handle
    }
    /// Whether remote ownership and all local invocations have ended.
    pub const fn can_unmap(&self) -> bool {
        matches!(self.state, State::Attached | State::Stopped)
    }
    /// Outstanding invocation, if any.
    pub fn pending(&self) -> Option<Ticket> {
        self.pending.map(|p| p.ticket)
    }
    /// Last accepted offset in sensor ticks.
    pub const fn offset(&self) -> i64 {
        self.offset
    }
    /// Currently accepted registrations. Do not reuse a report handle
    /// while old samples with that handle may still be queued.
    pub fn streams(&self) -> impl Iterator<Item = Registration> + '_ {
        self.slots.iter().filter_map(|s| s.0)
    }
    fn find(&self, id: Id) -> Option<usize> {
        self.slots
            .iter()
            .position(|slot| slot.0.is_some_and(|r| r.id == id))
    }
    fn plan(&self, change: Change<'_>) -> Result<Effect> {
        Ok(match change {
            Change::Offset(value) => Effect::Offset(value),
            Change::Remove(id) => Effect::Store(self.find(id).ok_or(STREAM)?, Slot::EMPTY),
            Change::Set(stream) => {
                let entry = Registration {
                    id: stream.id(),
                    token: stream.token,
                };
                if let Some(token) = entry.token
                    && self.streams().any(|r| {
                        r.id != entry.id && r.token.is_some_and(|t| t.handle == token.handle)
                    })
                {
                    return Err(REQUEST);
                }
                let index = if let Some(i) = self.find(entry.id) {
                    i
                } else {
                    if self.buffer.format == Format::Generic && self.streams().next().is_some() {
                        return Err(BUSY);
                    }
                    self.slots
                        .iter()
                        .position(|s| s.0.is_none())
                        .ok_or(STORAGE)?
                };
                Effect::Store(index, Slot(Some(entry)))
            }
        })
    }
    /// Validate and encode one service call without publishing it.
    /// A failed local check leaves the previous channel state intact.
    pub fn prepare<'b>(
        &mut self,
        h: &(impl Diag + ?Sized),
        command: Command<'_>,
        bytes: &'b mut [u8],
    ) -> Result<Invocation<'b>> {
        if self.pending.is_some() {
            return Err(BUSY);
        }
        let (method, effect, n) = match (self.state, self.handle, command) {
            (State::Attached, None, Command::Create) => {
                (Method::Create, Effect::Create, self.buffer.encode(bytes)?)
            }
            (State::Open, Some(id), Command::Configure(change)) => {
                let effect = self.plan(change)?;
                (
                    Method::Configure(id),
                    effect,
                    change.encode(self.buffer.format, bytes)?,
                )
            }
            (State::Open, Some(id), Command::Delete) => {
                if self.streams().next().is_some() {
                    return Err(BUSY);
                }
                (Method::Delete(id), Effect::Delete, 0)
            }
            _ => return Err(STATE),
        };
        self.serial = self.serial.checked_add(1).ok_or(TICKET)?;
        let ticket = Ticket {
            addr: self.addr,
            fd: self.buffer.fd,
            serial: self.serial,
        };
        self.pending = Some(Pending { ticket, effect });
        enter(h, &mut self.state, State::Prepared);
        Ok(Invocation {
            ticket,
            method,
            payload: &bytes[..n],
        })
    }
    fn check(&self, ticket: Ticket, state: State) -> Result<Pending> {
        if self.state != state {
            return Err(STATE);
        }
        self.pending.filter(|p| p.ticket == ticket).ok_or(TICKET)
    }
    fn settle(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        let state = if self.handle.is_some() {
            State::Open
        } else {
            State::Attached
        };
        enter(h, &mut self.state, state);
    }
    /// Cancel a local invocation only before service submission.
    pub fn cancel_unsent(&mut self, h: &(impl Diag + ?Sized), ticket: Ticket) -> Result<()> {
        self.check(ticket, State::Prepared)?;
        self.settle(h);
        Ok(())
    }
    /// Mark the invocation irrevocable before the service can observe it.
    /// Do this when handing off its arguments to the RPC transport.
    pub fn submit(&mut self, h: &(impl Diag + ?Sized), ticket: Ticket) -> Result<()> {
        self.check(ticket, State::Prepared)?;
        enter(h, &mut self.state, State::Waiting);
        Ok(())
    }
    /// Apply a correlated, definitive service response. Preserve all
    /// existing leases on rejection. A transport timeout is not a reply.
    pub fn complete(
        &mut self,
        h: &(impl Diag + ?Sized),
        ticket: Ticket,
        reply: Reply,
    ) -> Result<()> {
        let change = self.check(ticket, State::Waiting)?.effect;
        match (change, reply) {
            (_, Reply::Rejected(code)) => {
                self.settle(h);
                return Err(Error::Device(Fault::Rejected(code)));
            }
            (Effect::Create, Reply::Created(id)) => self.handle = Some(id),
            (Effect::Store(index, slot), Reply::Accepted) => self.slots[index] = slot,
            (Effect::Offset(ticks), Reply::Accepted) => self.offset = ticks,
            (Effect::Delete, Reply::Accepted) => {
                self.stopped(h);
                return Ok(());
            }
            _ => {
                self.lost(h);
                return Err(SEQUENCE);
            }
        }
        self.settle(h);
        Ok(())
    }
    /// Read a structured report without changing firmware cursors.
    /// The caller provides coherent DMA and indivisible aligned 32-bit
    /// counter reads. The writer must publish the counter after the record.
    /// Read at least once per 2^31 events. A malformed record is consumed
    /// once. A racing update returns [`Read::Retry`] without advancing.
    pub fn read(&mut self, dma: &impl DmaBuffer, h: &(impl Barrier + ?Sized)) -> Result<Read> {
        if self.handle.is_none() || self.state == State::Failed {
            return Err(STATE);
        }
        if self.buffer.format != Format::Structured {
            return Err(Error::Unsupported(Unsupported::Reporting));
        }
        if self.addr != dma.bus_addr() || dma.len() < self.buffer.bytes as usize {
            return Err(MAPPING);
        }
        self.cursor.poll(dma, h)
    }
    /// Quarantine on link loss, including before a create result arrives.
    pub fn lost(&mut self, h: &(impl Diag + ?Sized)) {
        enter(h, &mut self.state, State::Failed);
    }
    fn stopped(&mut self, h: &(impl Diag + ?Sized)) {
        self.pending = None;
        self.handle = None;
        self.offset = 0;
        self.slots.fill(Slot::EMPTY);
        enter(h, &mut self.state, State::Stopped);
    }
    /// Release local leases after confirmed peer reset, DMA quiescence
    /// and disposal of stale service responses.
    pub fn after_reset(&mut self, h: &(impl Diag + ?Sized)) {
        self.stopped(h);
    }
}
