//! Firmware reply validation, reordering and reference retirement.
//! See mfc_core_isr.c and mfc_core_nal_q.c. Only a terminal reply or
//! completed reset can release a frame to the client.
use crate::{
    Command, Completion, Decoded, Display, Encoded, Error, Fault, Features, Instance, Invalid,
    Phase, Reason, Result, Sequence, Setup, hdr, nal::Entry, regs as r, session::Pending,
};
use hw::{Barrier, Mmio};
use video::Memory;
use video::{Codec, Frame, Ownership, Queue, Session, Span, Tag, Ticket};

pub(crate) struct Reply<'a, M> {
    pub(crate) m: &'a M,
    pub(crate) queued: Option<&'a Entry>,
    pub(crate) features: Features,
}

impl<M: Mmio> Reply<'_, M> {
    // A valid data register may have all bits set. Validate the pending
    // register after sampling the entire response and before interpreting it.
    fn snapshot<T>(&self, value: Result<T>) -> Result<T> {
        if self.queued.is_none() && self.m.read(r::RISC2HOST_INT) == u32::MAX {
            return Err(Error::Gone);
        }
        value
    }
}

fn withdraw<B: Barrier + ?Sized, D: Memory, const N: usize>(
    b: &B,
    q: &mut Queue<D, N>,
    mut mask: u64,
) -> Result<()> {
    while mask != 0 {
        let i = mask.trailing_zeros() as usize;
        let t = q.state().at(i).ok_or(Fault::References)?.ticket;
        q.withdraw(b, t).map_err(Invalid::Video)?;
        mask &= mask - 1;
    }
    Ok(())
}

impl<D: Memory, const N: usize> Instance<D, N> {
    fn input_done<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        payload: Span,
        result: &mut Completion,
    ) -> Result<()> {
        let tag = self.input.state().frame(t).map_err(Invalid::Video)?.tag;
        self.input
            .complete(b, t, payload, tag, false)
            .map_err(Invalid::Video)?;
        result.input = Some(t);
        Ok(())
    }
    fn output_done<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        payload: Span,
        tag: Tag,
        retained: bool,
        result: &mut Completion,
    ) -> Result<()> {
        self.output
            .complete(b, t, payload, tag, retained)
            .map_err(Invalid::Video)?;
        result.output = Some(t);
        Ok(())
    }
    fn flush<B: Barrier + ?Sized>(&mut self, b: &B, result: &mut Completion) -> Result<()> {
        // Retire only jobs already executed, leaving future queue entries
        // device-owned until their own ACKs or queue stop.
        withdraw(b, &mut self.output, self.delayed)?;
        self.delayed = 0;
        self.hidden = 0;
        result.released |= self.output.update_references(0).map_err(Invalid::Video)?;
        Ok(())
    }
    fn header_done<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        p: Pending,
        reply: &Reply<'_, M>,
        result: &mut Completion,
    ) -> Result<()> {
        let stream = p.stream.ok_or(Invalid::Job)?;
        let m = reply.m;
        let (sequence, bytes) = match &self.setup {
            Setup::Decode {
                codec, controls, ..
            } => (
                Sequence::decoder(m, *codec, controls.fimv_size, reply.features, self.sbwc),
                m.read(r::D_DECODED_NAL_SIZE),
            ),
            Setup::Encode(e) => (
                Sequence::encoder(m, e).map(|s| (s, false)),
                m.read(r::E_STREAM_SIZE),
            ),
        };
        let (sequence, direct_only) = reply.snapshot(sequence)?;
        let payload = stream.payload(bytes)?;
        if let Some(t) = p.input {
            if bytes > stream.bytes {
                return Err(Fault::Length(bytes).into());
            }
            self.input_done(b, t, payload, result)?;
        }
        if let Some(t) = p.output {
            let tag = self.output.state().frame(t).map_err(Invalid::Video)?.tag;
            self.output_done(b, t, payload, tag, false, result)?;
        }
        result.bytes = bytes;
        self.sequence = Some(sequence);
        self.direct_only = direct_only;
        self.phase = Phase::Parsed;
        Ok(())
    }

    // A previously submitted source can be returned by a future frame.
    // Only pending sources from this or earlier completions are eligible.
    fn encode_done<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        p: Pending,
        r: Encoded,
        result: &mut Completion,
    ) -> Result<()> {
        let stream = p.stream.ok_or(Invalid::Job)?;
        let streamed = self.setup.feed().streamed();
        let eligible = self.delayed | p.input.map_or(0, Ticket::bit);
        let source = if r.source[0] != 0 {
            Some(
                self.input
                    .state()
                    .find(r.source[0])
                    .filter(|f| f.ownership == Ownership::Device && eligible & f.ticket.bit() != 0)
                    .ok_or(Fault::Address(r.source[0]))?,
            )
        } else if streamed {
            p.input
                .map(|t| self.input.state().frame(t))
                .transpose()
                .map_err(Invalid::Video)?
        } else {
            None
        };
        if r.bytes != 0
            && !streamed
            && (source.is_none() || r.stream != stream.base || r.offset != stream.offset)
        {
            return Err(Fault::Address(if source.is_none() {
                r.source[0]
            } else {
                r.stream
            })
            .into());
        }
        let payload = stream.payload(r.bytes)?;
        let raw = self.layout.ok_or(Invalid::State)?.surface.bytes();
        if let Some(f) = source {
            self.input_done(b, f.ticket, Span::prefix(raw), result)?;
            self.delayed = eligible & !f.ticket.bit();
        } else {
            self.delayed = eligible;
        }
        if let Some(t) = p.output {
            if r.bytes == 0 {
                self.output.withdraw(b, t).map_err(Invalid::Video)?;
            } else {
                self.output_done(
                    b,
                    t,
                    payload,
                    source.ok_or(Fault::Address(0))?.tag,
                    false,
                    result,
                )?;
            }
        }
        result.bytes = r.bytes;
        self.encoded = Some(r);
        if result.reason == Reason::SequenceEnd {
            withdraw(b, &mut self.input, self.delayed)?;
            self.delayed = 0;
            self.phase = Phase::Drained;
        } else if p.command == Command::Last {
            self.phase = Phase::Draining;
        }
        Ok(())
    }

    fn decoded_tag(&self, p: Pending) -> Result<Tag> {
        if let Some(t) = p.input {
            return Ok(self.input.state().frame(t).map_err(Invalid::Video)?.tag);
        }
        Ok(Tag::default())
    }
    fn display_slot(&self, r: &Decoded, step: Display, eligible: u64) -> Result<Option<Frame>> {
        if !matches!(step, Display::Display | Display::Both) {
            return Ok(None);
        }
        let addr = r.display.addresses[0];
        let slot = self.output.state().find(addr).ok_or(Fault::Address(addr))?;
        let repeating =
            slot.ownership.retained() && matches!(self.mode().codec, Codec::Vp9 | Codec::Av1);
        if !repeating && (slot.ownership != Ownership::Device || eligible & slot.ticket.bit() == 0)
        {
            return Err(Fault::Address(addr).into());
        }
        Ok(Some(slot))
    }
    fn source_consumed<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        p: Pending,
        step: Display,
        r: &Decoded,
        result: &mut Completion,
    ) -> Result<()> {
        if let Some(t) = p.input {
            if matches!(step, Display::Display | Display::Empty) {
                self.input.withdraw(b, t).map_err(Invalid::Video)?;
            } else {
                let s = p.stream.ok_or(Invalid::Job)?;
                if r.consumed > s.bytes {
                    return Err(Fault::Length(r.consumed).into());
                }
                self.input_done(b, t, s.payload(r.consumed)?, result)?;
                result.bytes = r.consumed;
            }
        }
        Ok(())
    }

    fn decoder_change<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        p: Pending,
        reply: &Reply<'_, M>,
        r: &Decoded,
        result: &mut Completion,
    ) -> Result<()> {
        // A full resolution change leaves earlier display frames to drain.
        // Inter-frame changes carry new memory minima in the SFR return bank.
        let update = if !r.resolution_change() && reply.queued.is_none() {
            let Setup::Decode {
                codec, controls, ..
            } = &self.setup
            else {
                return Err(Invalid::Operation.into());
            };
            Some(reply.snapshot(Sequence::decoder(
                reply.m,
                *codec,
                controls.fimv_size,
                reply.features,
                self.sbwc,
            ))?)
        } else {
            None
        };
        if let Some(t) = p.input {
            self.input.withdraw(b, t).map_err(Invalid::Video)?;
        }
        if let Some(t) = p.output {
            self.output.withdraw(b, t).map_err(Invalid::Video)?;
        }
        if let Some((s, direct_only)) = update {
            self.direct_only |= direct_only;
            self.flush(b, result)?;
            self.sequence = Some(s);
            self.layout = None;
            self.phase = Phase::Resizing;
        } else {
            self.phase = Phase::Changing;
        }
        Ok(())
    }

    fn decode_done<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        p: Pending,
        reply: &Reply<'_, M>,
        r: &Decoded,
        result: &mut Completion,
    ) -> Result<()> {
        let features = reply.features;
        if let Some((a, n)) = r.metadata {
            hdr::record(self.areas[4].ok_or(Fault::Metadata)?, a, n)?;
        }
        if r.resolution_change() || r.layout_change() {
            self.decoder_change(b, p, reply, r, result)?;
            self.decoded = Some(*r);
            return Ok(());
        }
        let step = r.transition()?;
        let tag = self.decoded_tag(p)?;
        let t = p.output.ok_or(Invalid::Job)?;
        let slot = self.output.state().frame(t).map_err(Invalid::Video)?;
        let decoded =
            matches!(step, Display::Decode | Display::Both) && r.decoded.addresses[0] != 0;
        if decoded && u64::from(r.decoded.addresses[0]) != slot.segment.addr.0 {
            return Err(Fault::Address(r.decoded.addresses[0]).into());
        }
        let eligible = self.delayed | if decoded { t.bit() } else { 0 };
        let output = self.display_slot(r, step, eligible)?;
        if r.used & !(eligible | self.output.state().retained()) != 0 {
            return Err(Fault::References.into());
        }
        self.source_consumed(b, p, step, r, result)?;
        if r.display.interlaced()
            || r.decoded.interlaced()
            || r.mbaff(self.mode().codec)
            || (r.consumed != 0 && p.stream.is_some_and(|s| r.consumed < s.bytes))
        {
            self.direct_only = true;
        }
        self.delayed = eligible;
        if decoded {
            self.tags[t.index()] = tag;
            let codec = self.mode().codec;
            if codec == Codec::Hevc && features.contains(Features::PIC_OUTPUT) && !r.output()
                || step == Display::Decode
                    && (matches!(codec, Codec::Vp8 | Codec::Vp9)
                        || codec == Codec::Av1 && r.av1 & (1 << 5) == 0)
            {
                self.hidden |= t.bit();
            }
        } else {
            self.output.withdraw(b, t).map_err(Invalid::Video)?;
        }
        if let Some(f) = output {
            let shown = f.ticket;
            if f.ownership.retained() {
                let (shown, new) = self
                    .output
                    .present_reference(shown, tag)
                    .map_err(Invalid::Video)?;
                result.output = Some(shown);
                result.shared = !new;
            } else {
                let size = self.layout.ok_or(Invalid::State)?.surface.bytes();
                self.output_done(
                    b,
                    shown,
                    Span::prefix(size),
                    self.tags[shown.index()],
                    r.used & shown.bit() != 0,
                    result,
                )?;
            }
            self.delayed &= !shown.bit();
            self.hidden &= !shown.bit();
        }
        let skipped = self.hidden & !r.used;
        withdraw(b, &mut self.output, skipped)?;
        self.hidden &= !skipped;
        self.delayed &= !skipped;
        result.released = self
            .output
            .update_references(r.used)
            .map_err(Invalid::Video)?;
        self.resize = false;
        if step == Display::Empty || result.reason == Reason::SequenceEnd {
            self.flush(b, result)?;
            if self.phase == Phase::Changing {
                self.sequence = None;
                self.layout = None;
                self.phase = Phase::Open;
            } else {
                self.phase = Phase::Drained;
            }
        } else if p.command == Command::Last && self.phase != Phase::Changing {
            self.phase = Phase::Draining;
        }
        self.decoded = Some(*r);
        Ok(())
    }

    pub(crate) fn finish<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        p: Pending,
        reply: &Reply<'_, M>,
        result: &mut Completion,
    ) -> Result<()> {
        if result.reason == Reason::Error || result.status.error() != 0 {
            // Only a completed command can be withdrawn. Preserve earlier
            // delayed buffers until close, abort or reset.
            self.cancel(b, p)?;
            self.phase = match p.command {
                Command::Open => Phase::Attached,
                Command::Header => Phase::Open,
                Command::InitBuffers if result.status.insufficient() => Phase::Parsed,
                _ => Phase::Failed,
            };
            return Ok(());
        }
        match p.command {
            Command::Open => {
                let id = reply.snapshot(Ok(reply.m.read(r::RET_INSTANCE_ID)))? & 0xffff;
                if id == 0xffff {
                    return Err(Fault::Instance(id).into());
                }
                self.number = Some(id as u16);
                self.phase = Phase::Open;
            }
            Command::Header => self.header_done(b, p, reply, result)?,
            Command::InitBuffers => self.phase = Phase::Streaming,
            Command::Frame | Command::Last => {
                if let Setup::Decode {
                    codec, controls, ..
                } = &self.setup
                {
                    let r = match reply.queued {
                        Some(q) => Decoded::queued(q),
                        None => reply.snapshot(Ok(Decoded::direct(
                            reply.m,
                            *codec,
                            *controls,
                            reply.features,
                        )))?,
                    };
                    self.decode_done(b, p, reply, &r, result)?;
                } else if matches!(result.reason, Reason::BufferFull | Reason::Slice) {
                    self.phase = Phase::Partial;
                } else {
                    let r = match reply.queued {
                        Some(q) => Encoded::queued(q),
                        None => reply.snapshot(Ok(Encoded::direct(reply.m)))?,
                    };
                    self.encode_done(b, p, r, result)?;
                }
            }
            Command::FlushPictures => {
                self.flush(b, result)?;
                self.phase = Phase::Streaming;
            }
            Command::Abort => {
                let inputs = self.input.state().pending();
                let outputs = self.output.state().pending();
                withdraw(b, &mut self.input, inputs)?;
                withdraw(b, &mut self.output, outputs)?;
                self.delayed = 0;
                self.phase = Phase::Streaming;
            }
            Command::Close => {
                self.reset(b);
                return Ok(());
            }
            _ => return Err(Invalid::Operation.into()),
        }
        self.active = self.active.checked_sub(1).ok_or(Invalid::Job)?;
        Ok(())
    }
}
