//! Messages and buffers of a session, firmware to host.
//!
//! One message can hold several packets. The status packets come into force
//! first, then every call reports at most one event, in packet order.
//! linux: `venus_hfi_response.c`.
use crate::{
    Controller, Error, Fault, Format, Id, Instance, Operation, Phase, Result, Setup, sizes::Kind,
    stream::work_kind,
};
use hw::{Barrier, Diag, DmaBuffer, Mmio};
use vidc_hfi::gen2::{
    self, Buffer, Class, Content, Message, Packet, Port as Wire, Sequence, firmware,
    id::{buffer_firmware as bit, command, information, picture, property as p},
};
use video::{Ownership, Port, Span, Tag, Ticket};

/// What a buffer ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum End {
    /// The last picture before a settings change. Stop the output, reserve
    /// buffers for the new format and start it again, or resume with
    /// [`Operation::Resume`] when the old buffers still fit.
    Settings,
    /// Everything before the drain. Continue with [`Operation::Resume`].
    Drain,
}
/// Coding type of a picture.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Picture(pub u32);
impl Picture {
    /// Decoding can start here.
    pub const fn sync(self) -> bool {
        self.0 & picture::IDR != 0
    }
    /// Predicted from both directions.
    pub const fn bidirectional(self) -> bool {
        self.0 & picture::B != 0
    }
    /// Decoded, but not meant for display.
    pub const fn hidden(self) -> bool {
        self.0 & picture::NO_SHOW != 0
    }
}
/// Status that arrives together with a buffer.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Report {
    /// Coding type.
    pub picture: Picture,
    /// This input makes no picture.
    pub silent: bool,
    /// The stream was damaged.
    pub corrupt: bool,
    /// The buffer was too small.
    pub overflow: bool,
    /// Worst compression ratio in 16.16, zero if unknown. An input to the
    /// caller's bandwidth estimate, as [`Self::complexity`].
    pub ratio: u32,
    /// Worst complexity factor in 16.16.
    pub complexity: u32,
}
/// A returned buffer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Done {
    /// Its reservation.
    pub ticket: Ticket,
    /// Valid bytes in it.
    pub payload: Span,
    /// Identifier of the reservation and the time stamp of the stream.
    pub tag: Tag,
    /// The firmware still reads the picture. After the release it stays
    /// reserved until [`Controller::recycle`] or [`Controller::retire`].
    pub retained: bool,
    /// Holds parameter sets only.
    pub headers: bool,
    /// Status.
    pub report: Report,
    /// The stream paused after this buffer.
    pub end: Option<End>,
}
/// Session event.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Event {
    /// The firmware finished an operation.
    Complete(Operation),
    /// An input buffer came back.
    Input(Done),
    /// An output buffer came back.
    Output(Done),
    /// The stream has new settings. The error tells why this session cannot
    /// follow. Then close it and open one with a larger limit.
    Settings(Result<Format>),
    /// The pause arrived without a buffer.
    End(End),
    /// The firmware dropped its reference to a picture. The reservation has
    /// ended, or it ends with the release when the client still holds the
    /// picture.
    Retired(Ticket),
    /// The firmware gave up the session.
    Failed(Error),
}

/// Progress inside the held message.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Cursor {
    session: Id,
    // Packets already handled.
    packet: usize,
    report: Report,
    end: Option<End>,
}

fn is_command(packet: Packet<'_>) -> bool {
    packet.class() == Ok(Class::Command)
}

// First pass over a session message.
struct Digest {
    report: Report,
    end: Option<End>,
    sequence: Option<Sequence>,
}
fn digest(
    message: Message<'_>,
    current: &Sequence,
    decoding: bool,
) -> core::result::Result<Digest, Fault> {
    let mut d = Digest {
        report: Report::default(),
        end: None,
        sequence: None,
    };
    let mut sequence = *current;
    let changes = decoding
        && message
            .packets()
            .any(|v| v.code == command::SETTINGS_CHANGE && v.port == Wire::Bitstream);
    for packet in message.packets() {
        let class = packet.class().map_err(Fault::Packet)?;
        if packet.flags & firmware::SESSION_ERROR != 0 && class != Class::SessionError {
            return Err(Fault::Rejected(packet.code));
        }
        match class {
            Class::SessionError => return Err(Fault::Session(packet.code)),
            Class::SystemError => return Err(Fault::System(packet.code)),
            Class::Information => match packet.code {
                information::DATA_CORRUPT => d.report.corrupt = true,
                information::BUFFER_OVERFLOW => d.report.overflow = true,
                information::DRAIN_LAST => d.end = Some(End::Drain),
                information::PSC_LAST => d.end = Some(End::Settings),
                _ => {}
            },
            Class::Property if packet.flags & firmware::INFORMATION != 0 => {}
            Class::Property => property(packet, &mut d.report)
                .and_then(|()| {
                    if changes && packet.port == Wire::Bitstream {
                        sequence.apply(&packet).map(drop)
                    } else {
                        Ok(())
                    }
                })
                .map_err(Fault::Packet)?,
            Class::Command => {}
        }
    }
    d.sequence = changes.then_some(sequence);
    Ok(d)
}
fn property(packet: Packet<'_>, r: &mut Report) -> vidc_hfi::Result<()> {
    match packet.code {
        p::NO_OUTPUT => r.silent = true,
        p::PICTURE_TYPE => r.picture = Picture(packet.word()?),
        p::WORST_COMPRESSION_RATIO => r.ratio = packet.word()?,
        p::WORST_COMPLEXITY_FACTOR => r.complexity = packet.word()?,
        _ => {}
    }
    Ok(())
}

impl<D: DmaBuffer, const N: usize> Instance<D, N> {
    // Pause marker of a buffer or notice.
    // linux: msm_vidc_allow_drain_last_flag, msm_vidc_allow_psc_last_flag
    fn finish(&mut self, end: End) -> core::result::Result<(), Fault> {
        let f = &mut self.flow;
        let (pending, last) = match end {
            End::Settings => (f.change, &mut f.change_last),
            End::Drain => (f.drain, &mut f.drain_last),
        };
        // A drain can overtake a settings change. The resume after the change
        // then releases the input before the drain ends, and the vendor check
        // would refuse the marker. The end of the drain holds the input again.
        if !pending || *last || !(f.input_held || matches!(end, End::Drain)) {
            return Err(Fault::Unexpected(match end {
                End::Settings => information::PSC_LAST,
                End::Drain => information::DRAIN_LAST,
            }));
        }
        *last = true;
        f.input_held = true;
        f.output_held = true;
        Ok(())
    }
    // linux: msm_vidc_state_change_input_psc
    fn settings(&mut self, port: Wire) -> core::result::Result<Option<Event>, Fault> {
        if !self.setup.mode().decoding() || self.flow.change {
            return Err(Fault::Unexpected(command::SETTINGS_CHANGE));
        }
        // The firmware confirms the settings it already uses.
        if port != Wire::Bitstream || !self.streaming[Port::Input as usize] {
            return Ok(None);
        }
        self.flow.input_held = true;
        if self.streaming[Port::Output as usize] {
            self.flow.change = true;
        } else {
            self.flow.first = true;
        }
        Ok(Some(Event::Settings(self.follow())))
    }
    fn answered<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        code: u32,
        port: Wire,
    ) -> core::result::Result<Option<Event>, Fault> {
        let Some(pending) = &mut self.pending else {
            return Err(Fault::Unexpected(code));
        };
        let op = pending.op;
        match pending.answer(code, port) {
            None => return Err(Fault::Unexpected(code)),
            Some(false) => return Ok(None),
            Some(true) => self.pending = None,
        }
        match op {
            Operation::Open => self.phase = Phase::Open,
            Operation::Close => self.reset(b, Phase::Closed),
            Operation::Drain => self.flow.input_held = true,
            Operation::Stop(side) => {
                let queue = match side {
                    Port::Input => &self.input,
                    Port::Output => &self.output,
                };
                // linux: msm_vidc_session_streamoff
                if queue.state().pending() != 0 {
                    return Err(Fault::Lease);
                }
                self.streaming[side as usize] = false;
                match side {
                    Port::Input => self.flow.input_held = true,
                    Port::Output => {
                        self.flow.output_held = true;
                        // No last picture can follow any more.
                        self.flow.change_last = self.flow.change;
                        self.flow.drain_last = self.flow.drain;
                    }
                }
            }
            Operation::Start(_) | Operation::Resume => {}
        }
        Ok(Some(Event::Complete(op)))
    }
    // linux: handle_release_internal_buffer
    fn returned(&mut self, kind: Kind, buffer: &Buffer) -> core::result::Result<(), Fault> {
        let part = self.plan.part(kind);
        let first = u64::from(self.base + part.offset);
        let slot = (0..part.count)
            .find(|n| first + u64::from(n * part.step) == buffer.address)
            .ok_or(Fault::Lease)?;
        self.queued[kind as usize] &= !(1 << slot);
        Ok(())
    }
    // linux: handle_input_buffer
    fn input_done<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        buffer: &Buffer,
        report: Report,
    ) -> core::result::Result<Option<Event>, Fault> {
        let Some(frame) = usize::try_from(buffer.index)
            .ok()
            .and_then(|i| self.input.state().at(i))
            .filter(|f| f.ownership == Ownership::Device)
        else {
            return Ok(None);
        };
        if frame.segment.addr.0 != buffer.address {
            return Err(Fault::Lease);
        }
        self.input
            .complete(b, frame.ticket, Span::default(), frame.tag, false)
            .map_err(|_| Fault::Lease)?;
        Ok(Some(Event::Input(Done {
            ticket: frame.ticket,
            payload: Span::default(),
            tag: frame.tag,
            retained: false,
            headers: buffer.flags & bit::CODEC_CONFIG != 0,
            report,
            end: None,
        })))
    }
    // linux: handle_output_buffer
    fn output_done<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        buffer: &Buffer,
        report: Report,
    ) -> core::result::Result<Option<Event>, Fault> {
        let decoding = self.setup.mode().decoding();
        let has = |flag| buffer.flags & flag != 0;
        let frame = self
            .output
            .state()
            .frames()
            .find(|f| f.segment.addr.0 == buffer.address);
        if decoding && has(bit::RELEASE_DONE) {
            let frame = frame
                .filter(|f| self.retiring & f.ticket.bit() != 0)
                .ok_or(Fault::Lease)?;
            return self.retired(frame.ticket).map(Some);
        }
        let end = if has(bit::LAST) {
            Some(End::Drain)
        } else if decoding && has(bit::PSC_LAST) {
            Some(End::Settings)
        } else {
            None
        };
        if let Some(end) = end {
            self.finish(end)?;
        }
        let alone = Ok(end.map(Event::End));
        let Some(frame) = frame else {
            return alone;
        };
        if frame.ownership != Ownership::Device {
            // The last use of a delivered picture ended. A retirement under
            // way ends with its own answer.
            // linux: handle_non_read_only_buffer
            if decoding
                && !has(bit::READONLY)
                && frame.ownership.retained()
                && self.retiring & frame.ticket.bit() == 0
            {
                return if end.is_some() {
                    self.retired(frame.ticket).and(alone)
                } else {
                    self.retired(frame.ticket).map(Some)
                };
            }
            return alone;
        }
        // The notice of a dropped reference can cross the recycling.
        // linux: handle_output_buffer ignores an unknown index
        if buffer.index as usize != frame.ticket.index() {
            return alone;
        }
        let retained = decoding && has(bit::READONLY) && end.is_none();
        // References live in the work memory when the output is a copy.
        if retained && self.queued[Kind::Dpb as usize] != 0 {
            return Err(Fault::Lease);
        }
        if let Setup::Encode(e) = &self.setup
            && (report.corrupt
                || (report.overflow
                    && buffer.bytes == 0
                    && e.control == gen2::RateControl::Constant))
        {
            return Err(Fault::Session(information::DATA_CORRUPT));
        }
        let payload = if end.is_some() {
            Span::default()
        } else {
            Span::new(buffer.start, buffer.bytes)
        };
        let tag = Tag::new(frame.tag.id, buffer.timestamp);
        self.output
            .complete(b, frame.ticket, payload, tag, retained)
            .map_err(|_| Fault::Lease)?;
        Ok(Some(Event::Output(Done {
            ticket: frame.ticket,
            payload,
            tag,
            retained,
            headers: has(bit::CODEC_CONFIG),
            report,
            end,
        })))
    }
    fn retired(&mut self, ticket: Ticket) -> core::result::Result<Event, Fault> {
        self.output.unpin(ticket).map_err(|_| Fault::Lease)?;
        self.retiring &= !ticket.bit();
        Ok(Event::Retired(ticket))
    }
    fn command<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        packet: Packet<'_>,
        report: Report,
    ) -> core::result::Result<Option<Event>, Fault> {
        match packet.code {
            command::SETTINGS_CHANGE => self.settings(packet.port),
            command::BUFFER => {
                let Some(buffer) = packet.buffer().map_err(Fault::Packet)? else {
                    return Ok(None);
                };
                if let Some(kind) = work_kind(buffer.kind) {
                    return self.returned(kind, &buffer).map(|()| None);
                }
                match (buffer.kind, self.host(packet.port)) {
                    (gen2::Kind::Bitstream | gen2::Kind::Raw, Some(Port::Input)) => {
                        self.input_done(b, &buffer, report)
                    }
                    (gen2::Kind::Bitstream | gen2::Kind::Raw, Some(Port::Output)) => {
                        self.output_done(b, &buffer, report)
                    }
                    _ => Err(Fault::Unexpected(command::BUFFER)),
                }
            }
            // linux: handle_session_subscribe_mode and _delivery_mode only
            // log.
            command::SUBSCRIBE_MODE | command::DELIVERY_MODE => Ok(None),
            code => self.answered(b, code, packet.port),
        }
    }
    fn broken(&mut self, fault: Fault) -> Event {
        self.phase = Phase::Failed;
        // Only a close can follow, and it needs no earlier reply.
        self.pending = None;
        self.error = Some(fault.into());
        Event::Failed(fault.into())
    }
}

impl<M: Mmio, D: DmaBuffer, const S: usize, const N: usize> Controller<'_, M, D, S, N> {
    pub(crate) fn next<B: Barrier + Diag + ?Sized>(
        &mut self,
        b: &B,
    ) -> Result<Option<(Id, Event)>> {
        loop {
            let Some(cursor) = self.cursor.take() else {
                if !self.transport.receive(b, &self.regs)? {
                    return Ok(None);
                }
                let message = self.transport.message().map_err(Fault::Packet)?;
                if message.session() == 0 {
                    self.system()?;
                } else if let Some(event) = self.begin()? {
                    return Ok(Some(event));
                }
                continue;
            };
            if let Some(event) = self.step(b, cursor)? {
                return Ok(Some((cursor.session, event)));
            }
        }
    }
    // Start a session message. Messages of a session that is gone are
    // dropped. linux: handle_response
    fn begin(&mut self) -> Result<Option<(Id, Event)>> {
        let message = self.transport.message().map_err(Fault::Packet)?;
        let session = Id(message.session());
        let Some(i) = self
            .instances
            .iter_mut()
            .flatten()
            .find(|i| i.id == session && !matches!(i.phase, Phase::Attached | Phase::Closed))
        else {
            return Ok(None);
        };
        let digest = match digest(message, &i.sequence, i.setup.mode().decoding()) {
            Ok(digest) => digest,
            Err(fault @ Fault::System(_)) => return Err(fault.into()),
            // The reply to a close can still follow in this state.
            Err(_) if i.phase == Phase::Failed => return Ok(None),
            Err(fault) => return Ok(Some((session, i.broken(fault)))),
        };
        if i.phase != Phase::Failed
            && !i.flow.change
            && let Some(sequence) = digest.sequence
        {
            i.sequence = sequence;
        }
        self.cursor = Some(Cursor {
            session,
            packet: 0,
            report: digest.report,
            end: digest.end,
        });
        Ok(None)
    }
    fn step<B: Barrier + ?Sized>(&mut self, b: &B, mut cursor: Cursor) -> Result<Option<Event>> {
        let Some(i) = self
            .instances
            .iter_mut()
            .flatten()
            .find(|i| i.id == cursor.session)
        else {
            return Ok(None);
        };
        let message = self.transport.message().map_err(Fault::Packet)?;
        for packet in message.packets().skip(cursor.packet) {
            cursor.packet += 1;
            if !is_command(packet) {
                continue;
            }
            // After a failure only the end of the session matters.
            if i.phase == Phase::Failed && !(packet.code == command::CLOSE && i.pending.is_some()) {
                continue;
            }
            match i.command(b, packet, cursor.report) {
                Ok(None) => {}
                Ok(event) => {
                    let rest = message.packets().skip(cursor.packet);
                    if cursor.end.is_some() || rest.into_iter().any(is_command) {
                        self.cursor = Some(cursor);
                    }
                    return Ok(event);
                }
                Err(fault) => return Ok(Some(i.broken(fault))),
            }
        }
        if i.phase == Phase::Open
            && let Some(end) = cursor.end
        {
            return Ok(Some(match i.finish(end) {
                Ok(()) => Event::End(end),
                Err(fault) => i.broken(fault),
            }));
        }
        Ok(None)
    }
    /// Handle the held message of the core. The value tells that the system
    /// initialization finished.
    /// linux: `handle_system_response`.
    pub(crate) fn system(&mut self) -> Result<Option<()>> {
        let message = self.transport.message().map_err(Fault::Packet)?;
        let mut ready = None;
        for packet in message.packets() {
            if packet.flags & firmware::SYSTEM_ERROR != 0
                || packet.class() == Ok(Class::SystemError)
            {
                return Err(Fault::System(packet.code).into());
            }
            match packet.code {
                command::INIT if packet.flags & firmware::SUCCESS != 0 => ready = Some(()),
                p::IMAGE_VERSION => {
                    if let Ok(Content::Words(words)) = packet.content() {
                        let mut text = [0; 128];
                        for (byte, value) in text
                            .iter_mut()
                            .zip(words.iter().flat_map(|w| w.to_le_bytes()))
                        {
                            *byte = value;
                        }
                        self.version = Some(text);
                    }
                }
                _ => {}
            }
        }
        Ok(ready)
    }
}
