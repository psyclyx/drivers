//! Shared ASM buffer reservation, publication and completion matching.
use super::{Completion, Tag};
use crate::{
    Client, Controller, Error, Fault, Invalid, Mapping, Notice, Payload, Result, Session,
    error::{ENDPOINT, PEER, STATE, payload, request},
    memory::{MEMORY, RANGE},
};
use apr::{Kind, domain, service};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, TagSet};
use ipc::Packet;
use q6::{
    Direction, Service,
    asm::{self, Block, Boundary, Event, Format, Frame, Metadata, Transfer},
    memory::{Handle, Region},
    pcm,
};
pub(super) const PERIOD: Error = Error::Invalid(Invalid::Period);
const SLOT: Error = Error::Invalid(Invalid::Slot);
const MISMATCH: Error = Error::Device(Fault::Mismatch);

#[derive(Clone, Copy)]
enum Slot {
    Free,
    Pending(Tag, u32),
    Captured(Tag, Metadata),
}

pub(super) struct Periods<D, const N: usize> {
    pub(super) mapping: Mapping<D>,
    pub(super) period: u32,
    stride: usize,
    pub(super) frame: usize,
    next: u32,
    tags: TagSet<u64>,
    slots: [Slot; N],
}

impl<D: DmaBuffer, const N: usize> Periods<D, N> {
    pub(super) fn new(buffer: D, period: usize, stride: usize) -> Result<Self> {
        if !(1..=64).contains(&N) || period == 0 || stride < period || !stride.is_multiple_of(32) {
            return Err(PERIOD);
        }
        if stride.checked_mul(N).is_none_or(|n| n > buffer.len()) {
            return Err(MEMORY);
        }
        let mapping = Mapping::new(buffer, Service::Asm)?;
        Ok(Self {
            mapping,
            period: u32::try_from(period).map_err(|_| PERIOD)?,
            stride,
            frame: 1,
            next: 0,
            tags: TagSet::with_count(N as u32),
            slots: [Slot::Free; N],
        })
    }

    pub(super) fn occupied(&self) -> u32 {
        self.tags.len()
    }
    pub(super) async fn prepare<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.mapping.assigned() && self.mapping.handle().is_none() {
            // A dropped wait for queue space has no published map. Recovery
            // is refused if a reply could have been lost on this generation.
            self.mapping.recover(h, c.channel())?;
        }
        if !self.mapping.assigned() {
            self.mapping.map(h, c).await?;
        }
        self.mapping.checked(c)?;
        Ok(())
    }
    pub(super) fn frame_bytes(&self, media: u32, format: Format<'_>) -> Result<usize> {
        match format {
            Format::Pcm(v, fmt) if v.id() == media => {
                fmt.check(v).map_err(request)?;
                let n = fmt.frame_bytes();
                if !(self.period as usize).is_multiple_of(n) {
                    return Err(PERIOD);
                }
                Ok(n)
            }
            Format::Codec(codec) if codec.id() == media => Ok(1),
            Format::AacPce(..) if media == asm::codec::AAC => Ok(1),
            Format::Encoded(_) if pcm::Version::from_id(media).is_none() => Ok(1),
            _ => Err(ENDPOINT),
        }
    }

    fn block(&self, id: asm::Stream, handle: Handle, slot: u8, bytes: u32, sequence: u32) -> Block {
        let address = self.mapping.region().address + (usize::from(slot) * self.stride) as u64;
        Block {
            stream: id,
            handle,
            region: Region { address, bytes },
            sequence,
        }
    }
    pub(super) fn submit<P: Packet + ?Sized, H: Barrier + Diag + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        session: &Session,
        write: Option<(&[u8], Boundary)>,
    ) -> Result<Option<Tag>> {
        c.checked(h)?;
        session.can_submit()?;
        let handle = self.mapping.checked(c)?;
        let n = write.map_or(self.period as usize, |(data, _)| data.len());
        if n == 0 || n > self.period as usize || !n.is_multiple_of(self.frame) {
            return Err(PERIOD);
        }
        let Some(slot) = self.tags.reserve() else {
            return Ok(None);
        };
        let offset = usize::from(slot) * self.stride;
        let block = self.block(session.id(), handle, slot, n as u32, self.next);
        let transfer = if let Some((data, boundary)) = write {
            self.mapping.buffer.write_bytes(offset, data);
            Transfer::Write(block, boundary)
        } else {
            Transfer::Read(block)
        };
        self.mapping.buffer.sync_for_device(offset, n);
        h.fence(Fence::DmaWrite);
        match c.try_data(h, &transfer) {
            Ok(Some(ticket)) => {
                let tag = Tag {
                    slot,
                    sequence: self.next,
                    token: ticket.header.token,
                };
                self.next = self.next.wrapping_add(1);
                self.slots[usize::from(slot)] = Slot::Pending(tag, n as u32);
                Ok(Some(tag))
            }
            other => {
                self.tags.release(slot);
                other.map(|_| None)
            }
        }
    }

    pub(super) fn complete<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        session: &Session,
        direction: Direction,
        notice: Notice,
    ) -> Result<Option<Completion>> {
        if notice.stream() != Some(session.id()) {
            return Ok(None);
        }
        session.current(c)?;
        if notice.generation != c.generation() {
            return Err(PEER);
        }
        let Some((tag, n)) = self.slots.iter().find_map(|slot| match slot {
            Slot::Pending(t, n) if t.token == notice.header.token => Some((*t, *n)),
            _ => None,
        }) else {
            return Ok(None);
        };
        let block = self.block(
            session.id(),
            self.mapping.handle().ok_or(STATE)?,
            tag.slot,
            n,
            tag.sequence,
        );
        let (op, request) = match direction {
            Direction::Playback => (
                asm::ASM_DATA_CMD_WRITE_V2,
                Transfer::Write(block, Boundary::PCM),
            ),
            Direction::Capture => (asm::ASM_DATA_CMD_READ_V2, Transfer::Read(block)),
        };
        let routed = matches_route(notice, session.id(), direction);
        let (status, metadata) = match notice.payload {
            Payload::Stream(Event::Done(done)) if routed => {
                done.check(request).map_err(payload)?;
                (done.status, done.capture)
            }
            Payload::Rejected(failed, status) if routed && failed == op && status != 0 => {
                (status, None)
            }
            Payload::Rejected(..) | Payload::Stream(Event::Done(_)) => return Err(MISMATCH),
            _ => return Ok(None),
        };
        let slot = usize::from(tag.slot);
        let capture = metadata.filter(|_| status == 0);
        let bytes = if let Some(m) = capture {
            if !(m.bytes as usize).is_multiple_of(self.frame) {
                return Err(MISMATCH);
            }
            h.fence(Fence::DmaRead);
            self.mapping
                .buffer
                .sync_for_cpu(slot * self.stride, n as usize);
            self.slots[slot] = Slot::Captured(tag, m);
            m.bytes
        } else {
            self.slots[slot] = Slot::Free;
            self.tags.release(tag.slot);
            if status == 0 { n } else { 0 }
        };
        Ok(Some(Completion {
            tag,
            status,
            bytes,
            capture,
        }))
    }

    pub(super) fn capture(&self, tag: Tag) -> Result<Metadata> {
        match self.slots.get(usize::from(tag.slot)) {
            Some(Slot::Captured(current, m)) if *current == tag => Ok(*m),
            _ => Err(SLOT),
        }
    }
    /// Copy samples only, starting at an offset relative to the first
    /// valid byte. Never exposes padding or adjacent DMA slots.
    pub(super) fn copy(&self, tag: Tag, offset: u32, dst: &mut [u8]) -> Result<usize> {
        let m = self.capture(tag)?;
        let available = m.bytes.checked_sub(offset).ok_or(RANGE)?;
        let n = dst.len().min(available as usize);
        let base = usize::from(tag.slot) * self.stride;
        self.mapping
            .buffer
            .read_bytes(base + (m.offset + offset) as usize, &mut dst[..n]);
        Ok(n)
    }
    /// Decode and bound one encoder frame descriptor. Returned offsets
    /// are relative to the start of the DMA slot, as in AVS.
    pub(super) fn frame(&self, tag: Tag, index: u32) -> Result<Frame> {
        let m = self.capture(tag)?;
        if !m.descriptors || index >= m.frames {
            return Err(RANGE);
        }
        let mut bytes = [0; Frame::BYTES];
        let base = usize::from(tag.slot) * self.stride;
        self.mapping
            .buffer
            .read_bytes(base + index as usize * Frame::BYTES, &mut bytes);
        Frame::parse(m, &bytes).map_err(payload)
    }
    /// Explicitly hand a completed capture period back to the allocator.
    pub(super) fn release(&mut self, tag: Tag) -> Result<()> {
        self.capture(tag)?;
        self.slots[usize::from(tag.slot)] = Slot::Free;
        self.tags.release(tag.slot);
        Ok(())
    }
    pub(super) fn discard(&mut self) {
        self.slots.fill(Slot::Free);
        self.tags.take_all();
    }

    pub(super) async fn unmap<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        if self.mapping.handle().is_some() {
            self.mapping.unmap(h, c).await
        } else if self.mapping.assigned() {
            self.mapping.recover(h, c.channel())
        } else {
            Ok(())
        }
    }
    pub(super) fn flushed<B: Barrier + ?Sized>(&mut self, h: &B) {
        h.fence(Fence::DmaRead);
        self.mapping
            .buffer
            .sync_for_cpu(0, self.mapping.buffer.len());
        self.discard();
    }
}
fn matches_route(notice: Notice, id: asm::Stream, direction: Direction) -> bool {
    let h = notice.header;
    if h.source.domain != domain::ADSP
        || h.destination.domain != domain::APPS
        || h.source.service != service::ASM
        || h.destination.service != service::ASM
        || h.source.port != id.port()
        || h.destination.port != id.port()
    {
        return false;
    }
    match notice.payload {
        Payload::Stream(Event::Done(_)) if matches!(h.kind, Kind::Response | Kind::Event) => {
            h.opcode
                == match direction {
                    Direction::Playback => asm::ASM_DATA_EVENT_WRITE_DONE_V2,
                    Direction::Capture => asm::ASM_DATA_EVENT_READ_DONE_V2,
                }
        }
        Payload::Rejected(..) => h.opcode == apr::BASIC_RSP_RESULT && h.kind == Kind::Response,
        _ => false,
    }
}

#[cfg(kani)]
#[kani::proof]
fn completion_requires_matching_direction_and_route() {
    let id = asm::Stream::new(1, 2).unwrap();
    let direction = if kani::any() {
        Direction::Capture
    } else {
        Direction::Playback
    };
    let request = apr::Header::adsp(
        service::ASM,
        id.port(),
        id.port(),
        1,
        asm::ASM_DATA_CMD_READ_V2,
    );
    let mut header = request.response(kani::any());
    header.source.domain = kani::any();
    header.source.service = kani::any();
    header.source.port = kani::any();
    header.destination.port = kani::any();
    header.kind = if kani::any() {
        Kind::Event
    } else {
        Kind::Response
    };
    let payload = Payload::Stream(Event::Done(asm::Completion {
        handle: Handle::new(Service::Asm, 1).unwrap(),
        address: 0x1000,
        status: 0,
        capture: None,
    }));
    let expected = if direction == Direction::Playback {
        asm::ASM_DATA_EVENT_WRITE_DONE_V2
    } else {
        asm::ASM_DATA_EVENT_READ_DONE_V2
    };
    let notice = Notice {
        generation: 1,
        header,
        payload,
    };
    assert_eq!(
        matches_route(notice, id, direction),
        header.source == request.destination
            && header.destination == request.source
            && header.opcode == expected
    );
}
