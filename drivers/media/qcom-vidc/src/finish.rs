//! Response validation and ownership transfer. Linux counterparts are
//! `hfi_response_handler.c` and the buffer handlers in `msm_vidc_common.c`.
use crate::{
    Controller, Error, Fault, Id, Instance, Invalid, Memory, Operation, Phase, Result, Token,
    session::{Pending, SequenceAction},
    transport::Queue,
};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use vidc_hfi::{
    Address, EmptyDone, Event as Notification, EventId, FillDone, Flags, Flush, Message, MessageId,
    Payload, Sequence, Status,
};
use video::{Ownership, Port, Span, Tag, Ticket};

/// One owner-visible event and its origin.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Notice {
    /// Originating session, or none for a system response.
    pub id: Option<Id>,
    /// Typed contents.
    pub event: Event,
}
/// Firmware reply or asynchronous notification.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Event {
    /// Completed control command.
    Complete(Token, Operation),
    /// A failed operation or an asynchronous session fault. Other sessions
    /// may continue. Abort this session before releasing its allocations.
    Rejected(Option<Token>, Error, u32),
    /// Private memory release acknowledgement while a command is outstanding.
    Released(u32),
    /// Source lease returned, including firmware status and statistics. The
    /// range is always empty for a decoder.
    Input(Ticket, Status, EmptyDone),
    /// Output lease completed. READ_ONLY reports a firmware reference.
    Output(Ticket, Status, FillDone),
    /// A private primary decoder picture came back.
    Private(u8),
    /// A VP9 reference from a previous generation was released at this IOVA.
    Retired(u32),
    /// A client picture is no longer referenced by firmware.
    Reference(Ticket),
    /// A sequence report. Inspect [`Phase::Changed`] for reconfiguration
    /// or [`Phase::Prepared`] to retry a blocked continuation.
    Sequence(Sequence),
    /// Firmware reports a nonfatal scaling limitation.
    Warning(Status, u32),
    /// Long-term reference use failed.
    LongTerm([u32; 2]),
    /// Firmware reported a property change.
    Property([u32; 2]),
    /// Reply already in flight after a session fault.
    Discarded(MessageId),
    /// Firmware image version arrived. Read it through [`Controller::version`].
    Version,
    /// System initialization acknowledgement.
    Initialized,
    /// Ping echoed.
    Pong(u32),
    /// Idle notification.
    Idle,
    /// Collapse request acknowledged.
    Prepared,
    /// System cache resource released.
    CacheReleased,
}

impl<D: DmaBuffer, const N: usize, F: video::Memory> Instance<D, N, F> {
    fn failed(&mut self, e: Error, detail: u32) -> Event {
        let token = self.pending.take().map(|p| p.token);
        self.phase = Phase::Failed;
        Event::Rejected(token, e, detail)
    }
    fn validate_extra(&self, p: Port, t: Ticket, addr: u32, required: bool) -> Result<()> {
        let r = self.group(p, t)?;
        if addr != 0 && r.addr != addr || required && (addr == 0 || !r.valid()) {
            return Err(Fault::Lease.into());
        }
        Ok(())
    }
    fn returned(&self, p: Port, addr: Address, tag: u32, extra: bool) -> Result<video::Frame> {
        let lease = self.queue(p).find(addr.data).ok_or(Fault::Lease)?;
        if lease.ownership != Ownership::Device
            || (p == Port::Input || tag != 0) && lease.ticket.generation() != u64::from(tag)
        {
            return Err(Fault::Lease.into());
        }
        self.validate_extra(p, lease.ticket, addr.extra, extra)?;
        Ok(lease)
    }
    fn empty<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        mut status: Status,
        mut done: EmptyDone,
    ) -> Result<Event> {
        // Of a packet of VP9 the firmware may leave whatever was there in all
        // but the address, the tag and the status, and in the status as well
        // if the packet only ends the stream. linux: msm_vidc_common.c
        // handle_ebd compares only the planes that a port has, and nothing of
        // a packet for the end.
        if self.setup.mode().decoding() {
            done.address.extra = 0;
            done.flags = done.flags.without(Flags::EXTRA);
            (done.offset, done.filled) = (0, 0);
        }
        let last = self.input.state().find(done.address.data);
        if last.is_some_and(|f| Some(f.ticket) == self.end) {
            status = Status::NONE;
            done.flags = Flags::EOS;
        }
        let f = self.returned(
            Port::Input,
            done.address,
            done.tag,
            done.flags.contains(Flags::EXTRA),
        )?;
        let payload = Span::new(done.offset, done.filled);
        self.input
            .complete(b, f.ticket, payload, f.tag, false)
            .map_err(|_| Fault::Lease)?;
        self.prepared[f.ticket.index()] = 0;
        Ok(Event::Input(f.ticket, status, done))
    }
    fn fill<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        status: Status,
        mut done: FillDone,
    ) -> Result<Event> {
        if done.domain != self.setup.domain()
            || done.stream > 1
            // Returned unused, on SM4350 this field and the frame size still
            // hold what the packet memory had before.
            || done.filled != 0
                && (done.view > 1 || done.view == 1 && done.compression.is_none())
        {
            return Err(Fault::Lease.into());
        }
        if done.flags.contains(Flags::DROP) {
            done.filled = 0;
        }
        let payload = Span::new(done.offset, done.filled);
        if done.stream == 0
            && let Some(areas) = self.retired.complete(done, status)?
        {
            b.fence(Fence::DmaRead);
            // A protected primary image has no CPU mapping. The
            // matching metadata is always in the ordinary arena.
            for area in areas.into_iter().skip(usize::from(self.is_protected())) {
                if area.valid() {
                    let offset = self.areas[0].offset(area.addr).ok_or(Fault::Lease)?;
                    self.private
                        .sync_for_cpu(offset as usize, area.len as usize);
                }
            }
            return Ok(Event::Retired(done.address.data));
        }
        if done.stream == 0 && self.setup.secondary() {
            let mem = self.memory().ok_or(Fault::Lease)?;
            let i =
                crate::retained::validate(mem.dpb, mem.dpb_extra, self.references, done, status)?;
            self.references &= !(1 << i);
            return Ok(Event::Private(i as u8));
        }
        let held = done.flags.contains(Flags::READ_ONLY);
        if (done.stream != 0) != self.setup.secondary()
            || held && (!self.setup.mode().decoding() || self.setup.secondary())
        {
            return Err(Fault::Lease.into());
        }
        let extra = done.flags.contains(Flags::EXTRA);
        let f = self.returned(Port::Output, done.address, done.tag, extra)?;
        if done.capacity > f.segment.len || !payload.fits(done.capacity) {
            return Err(Fault::Lease.into());
        }
        let tag = Tag::new(f.tag.id, done.time);
        self.output
            .complete(b, f.ticket, payload, tag, held)
            .map_err(|_| Fault::Lease)?;
        if extra {
            self.returned[f.ticket.index()] = f.ticket.generation();
        }
        Ok(Event::Output(f.ticket, status, done))
    }
    fn reference(&mut self, addr: Address, tag: u32) -> Result<Event> {
        let f = self.output.state().find(addr.data).ok_or(Fault::Lease)?;
        if tag != 0 && u64::from(tag) != f.ticket.generation() {
            return Err(Fault::Lease.into());
        }
        self.validate_extra(Port::Output, f.ticket, addr.extra, false)?;
        self.output.unpin(f.ticket).map_err(|_| Fault::Lease)?;
        Ok(Event::Reference(f.ticket))
    }
    fn changed(&mut self) {
        self.sequence_action = SequenceAction::Reconfigure;
        if self.phase != Phase::Paused {
            self.phase = Phase::Changed;
        }
    }
    fn sequence_change(&mut self, seq: Sequence) -> Result<Event> {
        if !self.setup.mode().decoding()
            || !matches!(self.phase, Phase::Running | Phase::Changed | Phase::Paused)
        {
            return Err(Fault::State.into());
        }
        let memory = self.memory.ok_or(Fault::State)?;
        // msm_vidc_common.c: handle_event_change. An unchanged allocation
        // can still require new stride, crop or interlace interpretation.
        let signal = self.signal.updated(self.setup.codec, &seq);
        let mut fits =
            seq.sufficient && self.sequence_action == SequenceAction::None && signal == self.signal;
        if let Some(size) = seq.size {
            let next = video::Size::new(size[0], size[1]).map_err(|_| Fault::Requirements)?;
            fits &= next == self.setup.size;
        }
        if let Some(depth) = seq.depth {
            fits &= crate::session::depth_fits(self.setup.pixel, depth);
        }
        if let Some(dpb) = seq.dpb {
            let count = if self.setup.secondary() {
                memory.dpb.count
            } else {
                memory.output.count
            };
            fits &= dpb.minimum <= u32::from(count);
        }
        if let Some(r) = seq.requirements {
            fits &= memory.covers(self.setup, self.contiguous, r);
        }
        self.sequence = Some(seq);
        self.signal = signal;
        if fits {
            self.sequence_action = SequenceAction::Continue;
        } else {
            self.changed();
        }
        Ok(Event::Sequence(seq))
    }
    fn notify(&mut self, status: Status, event: Notification<'_>) -> Result<Event> {
        match event {
            Notification::Error(EventId::Session, d) => {
                if matches!(
                    status,
                    Status::SESSION_INVALID_SCALE_FACTOR | Status::SESSION_UPSCALE_NOT_SUPPORTED
                ) {
                    return Ok(Event::Warning(status, d));
                }
                Ok(self.failed(Fault::Firmware(status).into(), d))
            }
            Notification::Error(_, _) => Err(Fault::Firmware(status).into()),
            Notification::Sequence(seq) => self.sequence_change(seq),
            Notification::Reference(addr, tag) => self.reference(addr, tag),
            Notification::LtrUseFailed(args) => Ok(Event::LongTerm(args)),
            Notification::Property(args, _) => Ok(Event::Property(args)),
        }
    }
    fn drain<B: Barrier + ?Sized>(&mut self, b: &B, queues: Flush, stop: bool) -> Result<()> {
        // Output flush can leave reference pictures with firmware.
        // Ownership of completed pictures stays with the client.
        if queues != Flush::Output {
            withdraw(&mut self.input, b)?;
            self.eos = false;
            self.end = None;
            self.recent = 0;
        }
        if queues != Flush::Input {
            withdraw(&mut self.output, b)?;
            if stop {
                self.output.update_references(0).map_err(|_| Fault::Lease)?;
                self.retired = crate::retained::Retired::default();
            } else if self.references != 0 {
                if self.setup.codec != video::Codec::Vp9
                    || self.sequence_action != SequenceAction::Reconfigure
                {
                    return Err(Fault::Lease.into());
                }
                self.retired
                    .keep(self.memory.as_ref().ok_or(Fault::State)?, self.references)?;
            }
            self.references = 0;
        }
        Ok(())
    }

    fn unregister_ack(&mut self, m: Message<'_>, pending: Pending) -> Result<Event> {
        let Payload::Released(1, &[address, ..]) = m.payload else {
            return Err(Fault::Unexpected(m.id).into());
        };
        let memory = self.memory().ok_or(Fault::State)?;
        let index = usize::from(pending.consumed);
        let (_, region) = memory
            .registrations(pending.op == Operation::Refresh)
            .nth(index)
            .ok_or(Fault::Lease)?;
        if pending.consumed >= pending.releases || address != region.addr {
            return Err(Fault::Lease.into());
        }
        self.pending = Some(Pending {
            consumed: pending.consumed + 1,
            ..pending
        });
        Ok(Event::Released(address))
    }
    fn negotiated<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: Message<'_>,
        refresh: bool,
    ) -> Result<Phase> {
        let Payload::Properties(props) = m.payload else {
            return Err(Fault::Unexpected(m.id).into());
        };
        let req = props.requirements().map_err(Fault::Packet)?;
        let floor = self.sequence.and_then(|s| s.dpb).map_or(0, |d| d.minimum);
        if refresh {
            let previous = self.memory().ok_or(Fault::State)?;
            b.fence(Fence::DmaRead);
            let start = previous.persistent;
            let end = previous.used;
            self.retired
                .available(self.areas[0], start, end, |offset, len| {
                    self.private.sync_for_cpu(offset, len);
                });
        }
        let plan = Memory::layout(
            self.setup,
            self.workspace(),
            req,
            N,
            self.contiguous,
            self.memory.as_ref().map(|m| (m, &self.retired)),
            floor,
        )?;
        // A partial pool can leave the firmware waiting indefinitely
        // for the advertised minimum number of destinations.
        plan.input.slot(self.areas[1], plan.input.count - 1)?;
        plan.output.slot(self.areas[2], plan.output.count - 1)?;
        if self
            .sequence
            .and_then(|s| s.requirements)
            .is_some_and(|r| !plan.covers(self.setup, self.contiguous, r))
        {
            return Err(Invalid::Workspace.into());
        }
        self.memory = Some(plan);
        self.returned.fill(0);
        self.prepared.fill(0);
        Ok(if refresh {
            Phase::Prepared
        } else {
            Phase::Ready
        })
    }
    fn acknowledge<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: Message<'_>,
        op: Operation,
    ) -> Result<Phase> {
        match op {
            Operation::Open => Ok(Phase::Open),
            Operation::Configure | Operation::Refresh => {
                self.negotiated(b, m, op == Operation::Refresh)
            }
            Operation::Load => Ok(Phase::Loaded),
            Operation::Start | Operation::Resume => {
                Ok(if self.sequence_action == SequenceAction::Reconfigure {
                    Phase::Changed
                } else {
                    Phase::Running
                })
            }
            Operation::Pause => Ok(Phase::Paused),
            Operation::Flush(queues) => {
                if m.payload != Payload::Flushed(queues) {
                    return Err(Fault::Unexpected(m.id).into());
                }
                self.drain(b, queues, false)?;
                Ok(if self.phase == Phase::Changed && queues != Flush::Input {
                    Phase::Flushed
                } else {
                    self.phase
                })
            }
            Operation::Stop => {
                self.drain(b, Flush::All, true)?;
                if self.sequence_action == SequenceAction::Continue {
                    self.sequence_action = SequenceAction::None;
                }
                Ok(Phase::Stopped)
            }
            Operation::Release => Ok(Phase::Released),
            Operation::End | Operation::Abort => {
                self.reset(b, Phase::Closed);
                Ok(Phase::Closed)
            }
        }
    }
    fn dispatch<B: Barrier + ?Sized>(&mut self, b: &B, m: Message<'_>) -> Result<Event> {
        if self.phase == Phase::Failed && m.id != MessageId::Abort {
            return Ok(Event::Discarded(m.id));
        }
        match m.payload {
            Payload::Empty(done) => return self.empty(b, m.status, done),
            Payload::Fill(done) => return self.fill(b, m.status, done),
            Payload::Event(evt) => return self.notify(m.status, evt),
            _ => {}
        }
        let p = self.pending.ok_or(Fault::Unexpected(m.id))?;
        if !m.status.ok() && m.status != Status::SESSION_SAME_STATE_OPERATION {
            return Ok(self.failed(Fault::Firmware(m.status).into(), 0));
        }
        if m.id == MessageId::Unregister {
            return self.unregister_ack(m, p);
        }
        if m.id != p.op.expected() || p.consumed != p.releases {
            return Err(Fault::Unexpected(m.id).into());
        }
        match self.acknowledge(b, m, p.op) {
            Ok(next) => {
                self.pending = None;
                self.phase = next;
                Ok(Event::Complete(p.token, p.op))
            }
            Err(e @ (Error::Invalid(_) | Error::Unsupported(_))) => Ok(self.failed(e, 0)),
            Err(e) => Err(e),
        }
    }
}
fn withdraw<B: Barrier + ?Sized, D: video::Memory, const N: usize>(
    queue: &mut video::Queue<D, N>,
    b: &B,
) -> Result<()> {
    let mut pending = queue.state().pending();
    while pending != 0 {
        let index = pending.trailing_zeros() as usize;
        let frame = queue.state().at(index).ok_or(Fault::Lease)?;
        queue.withdraw(b, frame.ticket).map_err(|_| Fault::Lease)?;
        pending &= pending - 1;
    }
    Ok(())
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize, F: video::Memory>
    Controller<'_, M, D, S, N, F>
{
    pub(crate) fn receive<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Notice>> {
        let Some(m) = self.transport.receive(b, &self.regs, Queue::Message)? else {
            return Ok(None);
        };
        let id = m.sid.map(Id);
        if matches!(m.status, Status::SYS_NOC_ERROR | Status::SYS_FATAL) {
            return Err(Fault::Firmware(m.status).into());
        }
        let event = if let Some(id) = id {
            let i = self
                .instances
                .iter_mut()
                .flatten()
                .find(|i| i.id == id)
                .ok_or(Fault::Session(id.0))?;
            let event = i.dispatch(b, m)?;
            if i.sequence_action == SequenceAction::Continue
                && i.phase == Phase::Running
                && i.pending.is_none()
            {
                // OX holds pictures even when existing buffers suffice.
                // Keep the session ready to retry until CONTINUE commits.
                i.phase = Phase::Prepared;
                let setup = i.setup;
                let index = self.index(id)?;
                if self.admission(id, setup).is_err() {
                    self.instances[index]
                        .as_mut()
                        .ok_or(Fault::Session(id.0))?
                        .changed();
                } else {
                    match self.publish_continue(b, index) {
                        Err(Error::Invalid(Invalid::Full)) => {}
                        result => result?,
                    }
                }
            }
            event
        } else {
            if !m.status.ok() {
                return Err(Fault::Firmware(m.status).into());
            }
            match (m.id, m.payload) {
                (MessageId::Init, Payload::Properties(_))
                    if self.state == crate::State::Initializing =>
                {
                    Event::Initialized
                }
                (MessageId::SystemGet, Payload::Properties(props)) => {
                    self.version = Some(props.version().map_err(Fault::Packet)?);
                    Event::Version
                }
                (MessageId::Ping, Payload::Cookie(cookie)) if self.ping == Some(cookie) => {
                    self.ping = None;
                    Event::Pong(cookie)
                }
                (MessageId::ReleaseCache, Payload::Cookie(1)) if self.cached => {
                    self.cached = false;
                    Event::CacheReleased
                }
                (MessageId::Collapse, Payload::Ack) => Event::Prepared,
                (MessageId::Idle, Payload::Ack) => Event::Idle,
                _ => return Err(Fault::Unexpected(m.id).into()),
            }
        };
        Ok(Some(Notice { id, event }))
    }
}
