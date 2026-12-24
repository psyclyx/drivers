//! Nonblocking HFI submission and publication of complete batches.
//!
//! Frame ownership changes only after all commands in the batch fit.
//! A rejected pair leaves both reservations staged.
use crate::{
    Change, Control, Controller, Demand, Error, Fault, Id, Instance, Invalid, Operation, Phase,
    Request, Result, Settings, Setup, Token,
    ctrl::read,
    regs as r,
    session::{Pending, SequenceAction, check_sequence},
    transport::Batch,
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Mmio};
use vidc_hfi::{Action, Command, Flags, Frame, Region, property};
use video::{Port, Span, Ticket};

impl<D: DmaBuffer, const N: usize, F: video::Memory> Instance<D, N, F> {
    fn validate_command(&self, op: Operation) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if !op.permits(self.phase)
            || op == Operation::Start && self.sequence_action != SequenceAction::None
        {
            return Err(Invalid::State.into());
        }
        if op == Operation::Refresh {
            check_sequence(self.setup, self.sequence.as_ref().ok_or(Invalid::State)?)?;
            if self.output.state().occupied() != 0 {
                return Err(Invalid::Busy.into());
            }
        }
        if op == Operation::End
            && (self.input.state().occupied() != 0 || self.output.state().occupied() != 0)
        {
            return Err(Invalid::Busy.into());
        }
        Ok(())
    }
    fn private_for_device<B: Barrier + ?Sized>(&mut self, b: &B, refresh: bool) -> Result<()> {
        let memory = self.memory.ok_or(Invalid::State)?;
        let start = if refresh { memory.persistent } else { 0 };
        self.retired
            .available(self.areas[0], start, memory.used, |offset, len| {
                self.private.sync_for_device(offset, len);
            });
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    fn command<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        batch: &mut Batch<'_, D, B>,
        op: Operation,
        token: Token,
    ) -> Result<()> {
        let sid = self.id.0;
        let setup = self.setup;
        let mut releases = 0;
        match op {
            Operation::Open => batch.emit(Command::Open {
                sid,
                domain: setup.domain(),
                codec: setup.wire_codec()?,
            })?,
            Operation::Flush(queues) => batch.emit(Command::Flush { sid, queues })?,
            Operation::Configure | Operation::Refresh => {
                let refresh = op == Operation::Refresh;
                if refresh {
                    releases = self
                        .memory
                        .ok_or(Invalid::State)?
                        .buffers(batch, sid, true, true)?;
                }
                let floor = self.sequence.and_then(|s| s.dpb).map_or(0, |d| d.minimum);
                setup.stream_properties(refresh, floor, self.is_protected(), |key, value| {
                    batch.emit(Command::Set { sid, key, value })
                })?;
                batch.emit(Command::Get {
                    sid,
                    key: property::CONFIG_BUFFER_REQUIREMENTS,
                })?;
            }
            _ => {
                if op == Operation::Load {
                    self.memory
                        .ok_or(Invalid::State)?
                        .buffers(batch, sid, false, false)?;
                } else if op == Operation::End && self.phase == Phase::Released {
                    releases = self
                        .memory
                        .ok_or(Invalid::State)?
                        .buffers(batch, sid, false, true)?;
                }
                batch.emit(Command::Session {
                    sid,
                    action: op.action().ok_or(Invalid::State)?,
                })?;
                if op == Operation::Load {
                    self.private_for_device(b, false)?;
                }
            }
        }
        self.pending = Some(Pending {
            token,
            op,
            releases,
            consumed: 0,
        });
        Ok(())
    }
    fn live(&self) -> Result<()> {
        if self.pending.is_some() {
            return Err(Invalid::Busy.into());
        }
        if self.phase != Phase::Running {
            return Err(Invalid::State.into());
        }
        Ok(())
    }
    fn descriptor(&self, p: Port, t: Ticket, data: Span, mut flags: Flags) -> Result<Frame> {
        let slot = match p {
            Port::Input => self.input.staged(t),
            Port::Output => self.output.staged(t),
        }
        .map_err(Invalid::Video)?;
        let plan = self.memory().ok_or(Invalid::State)?.port(p);
        let state = self.queue(p);
        if state.pending().count_ones() >= u32::from(plan.count) {
            return Err(Invalid::Capacity.into());
        }
        if !slot.segment.addr.is_aligned(u64::from(plan.alignment))
            || slot.segment.len < plan.bytes
            || !data.fits(slot.segment.len)
        {
            return Err(Invalid::Mapping.into());
        }
        let extra = self.group(p, t)?;
        if p == Port::Input {
            let permitted = Flags::EOS
                | Flags::START
                | Flags::DECODE_ONLY
                | Flags::END
                | Flags::SYNC
                | Flags::EXTRA
                | Flags::CONFIG
                | Flags::INVALID_TIME
                | Flags::SUBFRAME
                | Flags::REPEAT
                | Flags::END_SEQUENCE
                | Flags::DISCONTINUITY
                | Flags::TRANSPORT_ERROR;
            if self.eos
                || data.len == 0 && !flags.contains(Flags::EOS)
                || !flags.without(permitted).is_empty()
            {
                return Err(Invalid::Parameters.into());
            }
            if !self.setup.mode().decoding() && data.len != 0 {
                let surface = self.setup.pixel.surface(self.setup.size, false)?;
                if data.offset != 0 || data.len < surface.used() {
                    return Err(Invalid::Geometry.into());
                }
            }
            if self.setup.metadata.input() && self.prepared[t.index()] != t.generation() {
                return Err(Invalid::Metadata.into());
            }
            if extra.valid() {
                flags |= Flags::EXTRA;
            } else if flags.contains(Flags::EXTRA) {
                return Err(Invalid::Metadata.into());
            }
        }
        let tag = u32::try_from(t.generation()).map_err(|_| Invalid::Exhausted)?;
        Ok(Frame {
            data: Region {
                addr: slot.segment.addr.0 as u32,
                len: slot.segment.len,
            },
            extra,
            offset: data.offset,
            filled: data.len,
            flags,
            time: slot.tag.time_us,
            tag,
        })
    }
    fn publish<B: Barrier + ?Sized>(&mut self, b: &B, p: Port, t: Ticket) -> Result<()> {
        let extra = self.group(p, t)?;
        if extra.valid() {
            let offset = self.areas[0].offset(extra.addr).ok_or(Invalid::Mapping)? as usize;
            let n = extra.len as usize;
            if p == Port::Output {
                self.returned[t.index()] = 0;
                self.private.zero(offset, n);
            } else if self.prepared[t.index()] != t.generation() {
                // Unused but firmware-required metadata plane.
                if n < 24 {
                    return Err(Invalid::Metadata.into());
                }
                self.private.zero(offset, 24);
                self.private.write_u32_le(offset, 24);
            }
            self.private.sync_for_device(offset, n);
        }
        match p {
            Port::Input => self.input.publish(b, t),
            Port::Output => self.output.publish(b, t),
        }
        .map_err(Invalid::Video)?;
        Ok(())
    }
    fn frames<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        batch: &mut Batch<'_, D, B>,
        request: Request,
    ) -> Result<()> {
        self.live()?;
        if request.input.is_none() && request.output.is_none() {
            return Err(Invalid::Parameters.into());
        }
        let sid = self.id.0;
        let refs = self
            .memory()
            .ok_or(Invalid::State)?
            .references(batch, sid, self.references)?;
        if let Some(ticket) = request.output {
            let frame = self.descriptor(Port::Output, ticket, Span::prefix(0), Flags::NONE)?;
            batch.emit(Command::Fill {
                sid,
                secondary: self.setup.secondary(),
                frame,
            })?;
        }
        if let Some(input) = request.input {
            let frame = self.descriptor(Port::Input, input.ticket, input.data, input.flags)?;
            batch.emit(Command::Empty {
                sid,
                domain: self.setup.domain(),
                frame,
            })?;
        }
        if let Some(input) = request.input {
            self.publish(b, Port::Input, input.ticket)?;
            self.eos = input.flags.contains(Flags::EOS);
            self.end = (input.data.len == 0).then_some(input.ticket);
            self.recent = input.data.len.max(self.recent - self.recent / 4);
        }
        if let Some(output) = request.output {
            self.publish(b, Port::Output, output)?;
        }
        self.references = refs;
        Ok(())
    }
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize, F: video::Memory>
    Controller<'_, M, D, S, N, F>
{
    pub(crate) fn admission(&self, id: Id, candidate: Setup) -> Result<()> {
        let current = self.instance(id)?;
        if current.is_protected() {
            candidate.check_protected()?;
        }
        let mut demand = Demand::stream(candidate, current.recent)?;
        for i in self.instances.iter().flatten() {
            if i.id != id
                && (matches!(
                    i.phase,
                    Phase::Running
                        | Phase::Paused
                        | Phase::Changed
                        | Phase::Flushed
                        | Phase::Prepared
                ) || i.pending.is_some_and(|p| p.op == Operation::Start))
            {
                demand = demand.combine(i.demand()?)?;
            }
        }
        let needed = self.cfg.policy.select(demand)?;
        if needed.hz > self.held.vote.hz || needed.bandwidth > self.held.vote.bandwidth {
            return Err(Invalid::Rate.into());
        }
        Ok(())
    }
    #[inline]
    fn offer<B: Barrier + Diag + ?Sized, T>(
        &mut self,
        h: &B,
        f: impl FnOnce(&mut Self) -> Result<T>,
    ) -> Result<T> {
        self.running()?;
        let status = read(&self.regs, r::INTR_STATUS).map_err(|e| self.fail(h, e))?;
        if r::Sources(status).contains(r::Sources::WATCHDOG) {
            return Err(self.fail(h, Fault::Watchdog.into()));
        }
        f(self).map_err(|e| match e {
            Error::Device(_) | Error::Gone => self.fail(h, e),
            _ => e,
        })
    }
    /// Publish one lifecycle command and return immediately. Only one
    /// response-bearing command may be active per session.
    #[inline]
    pub fn issue<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        op: Operation,
    ) -> Result<Token> {
        self.offer(h, |c| {
            let index = c.index(id)?;
            let i = c.instances[index].as_ref().ok_or(Invalid::Session)?;
            i.validate_command(op)?;
            if op == Operation::Start {
                c.admission(id, i.setup)?;
            }
            let sequence = c.serial.checked_add(1).ok_or(Invalid::Exhausted)?;
            let token = Token { id, sequence };
            let i = c.instances[index].as_mut().ok_or(Invalid::Session)?;
            let mut batch = c.transport.batch(h)?;
            i.command(h, &mut batch, op, token)?;
            c.serial = sequence;
            batch.commit(&c.regs);
            Ok(token)
        })
    }
    /// Queue a single source, a destination, or both. The output and
    /// any private compressed reference surfaces are sent first.
    /// The 32-bit cookie on the wire is the ticket generation.
    #[inline]
    pub fn enqueue<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        request: Request,
    ) -> Result<()> {
        self.offer(h, |c| {
            let index = c.index(id)?;
            let i = c.instances[index].as_mut().ok_or(Invalid::Session)?;
            let mut batch = c.transport.batch(h)?;
            i.frames(h, &mut batch, request)?;
            batch.commit(&c.regs);
            Ok(())
        })
    }
    /// Supply any outstanding primary reference buffers in a split
    /// decoder. [`Self::enqueue`] also does this as needed.
    pub fn prime<B: Barrier + Diag + ?Sized>(&mut self, h: &B, id: Id) -> Result<()> {
        self.offer(h, |c| {
            let index = c.index(id)?;
            let i = c.instances[index].as_mut().ok_or(Invalid::Session)?;
            i.live()?;
            let mut batch = c.transport.batch(h)?;
            i.references =
                i.memory()
                    .ok_or(Invalid::State)?
                    .references(&mut batch, id.0, i.references)?;
            batch.commit(&c.regs);
            Ok(())
        })
    }
    /// Resume after reconfiguration, or retry a sufficient-resource
    /// notification blocked by a full command ring. In either case the
    /// instance reports [`Phase::Prepared`]. OX sends no reply to CONTINUE.
    /// A later rejection arrives as a session error.
    pub fn continue_stream<B: Barrier + Diag + ?Sized>(&mut self, h: &B, id: Id) -> Result<()> {
        self.offer(h, |c| {
            let index = c.index(id)?;
            c.admission(id, *c.instance(id)?.setup())?;
            c.publish_continue(h, index)
        })
    }
    pub(crate) fn publish_continue<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        index: usize,
    ) -> Result<()> {
        let i = self.instances[index].as_mut().ok_or(Invalid::Session)?;
        if i.phase != Phase::Prepared
            || i.pending.is_some()
            || i.sequence_action == SequenceAction::None
        {
            return Err(Invalid::State.into());
        }
        let refresh = i.sequence_action == SequenceAction::Reconfigure;
        let memory = i.memory().ok_or(Invalid::State)?;
        let mut batch = self.transport.batch(h)?;
        let sid = i.id.0;
        if refresh {
            memory.buffers(&mut batch, sid, true, false)?;
        }
        batch.emit(Command::Session {
            sid,
            action: Action::Continue,
        })?;
        if refresh {
            let refs = memory.references(&mut batch, sid, 0)?;
            i.private_for_device(h, true)?;
            i.references = refs;
        }
        i.phase = Phase::Running;
        i.sequence_action = SequenceAction::None;
        batch.commit(&self.regs);
        Ok(())
    }
    /// Queue one live encoder property before the next source. Read
    /// subsequent session-error events to detect firmware rejection.
    pub fn change<B: Barrier + Diag + ?Sized>(
        &mut self,
        h: &B,
        id: Id,
        change: Change,
    ) -> Result<()> {
        self.offer(h, |c| {
            let mut next = c.instance(id)?.setup;
            c.instance(id)?.live()?;
            let Settings::Encode(mut encoder) = next.settings else {
                return Err(Invalid::State.into());
            };
            if let Change::Bitrate(value) = change {
                if matches!(encoder.control, Control::Off | Control::Quality) {
                    return Err(Invalid::Parameters.into());
                }
                encoder.bitrate = value;
                next.settings = Settings::Encode(encoder);
                c.admission(id, next)?;
            }
            let index = c.index(id)?;
            let mut batch = c.transport.batch(h)?;
            let mut set = |key, value: &[u32]| {
                batch.emit(Command::Set {
                    sid: id.0,
                    key,
                    value,
                })
            };
            match change {
                Change::KeyFrame => set(property::CONFIG_VENC_REQUEST_SYNC_FRAME, &[])?,
                Change::Bitrate(value) => {
                    set(property::CONFIG_VENC_TARGET_BITRATE, &[value, 0xff])?;
                }
                Change::Quantizers(q) => {
                    encoder.qp = Some(q);
                    encoder.check(next)?;
                    set(property::CONFIG_VENC_FRAME_QP, &q.payload()?)?;
                }
                Change::Mark(n) if n < encoder.long_term => {
                    set(property::CONFIG_VENC_MARKLTRFRAME, &[n.into()])?;
                }
                Change::Use(mask) if mask > 0 && mask < (1 << encoder.long_term) => {
                    set(property::CONFIG_VENC_USELTRFRAME, &[mask.into(), 1, 0])?;
                }
                _ => return Err(Invalid::Parameters.into()),
            }
            c.instances[index].as_mut().ok_or(Invalid::Session)?.setup = next;
            batch.commit(&c.regs);
            Ok(())
        })
    }
    /// Queue an independent ping. The reply echoes the supplied cookie.
    pub fn ping<B: Barrier + Diag + ?Sized>(&mut self, h: &B, cookie: u32) -> Result<()> {
        self.offer(h, |c| {
            if c.ping.is_some() {
                return Err(Invalid::Busy.into());
            }
            let mut batch = c.transport.batch(h)?;
            batch.emit(Command::Ping(cookie))?;
            c.ping = Some(cookie);
            batch.commit(&c.regs);
            Ok(())
        })
    }
}
