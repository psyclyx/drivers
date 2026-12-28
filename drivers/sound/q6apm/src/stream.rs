//! Independently tagged DMA periods of a shared memory endpoint.
//! linux: q6apm_write_async, q6apm_read, q6apm_alloc_fragments and
//! graph_callback.
use crate::{
    Client, Controller, Error, Fault, Graph, Invalid, Mapping, Notice, Payload, Result,
    error::{BUSY, DIRECTION, ENDPOINT, MEMORY, PEER, PERIOD, RANGE},
};
use audioreach::{
    apm::Handle,
    data::{self, Buffer, Captured, Flags},
};
use hw::{Barrier, Diag, DmaBuffer, Fence, Hal, TagSet};
use ipc::Packet;
const SLOT: Error = Error::Invalid(Invalid::Slot);
const MISMATCH: Error = Error::Device(Fault::Mismatch);
/// Data direction, seen from the host.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    /// The host fills buffers of a write endpoint or a pull mode ring.
    Playback,
    /// The DSP fills buffers of a read endpoint or a push mode ring.
    Capture,
}
/// Identity of a single period submission.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tag {
    /// Allocation index.
    pub slot: u8,
    /// GPR correlation token.
    pub token: u32,
}
/// Validated handback of one period.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Completion {
    /// Submission identifier.
    pub tag: Tag,
    /// DSP status, zero on success.
    pub status: u32,
    /// Bytes consumed or captured.
    pub bytes: u32,
    /// Capture details, present on successful read only.
    pub capture: Option<Captured>,
}
/// Timing and boundary marks of a playback period.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Mark {
    /// Presentation time in microseconds.
    pub timestamp: Option<u64>,
    /// Further flags, such as [`Flags::LAST`].
    pub flags: Flags,
}
#[derive(Clone, Copy)]
enum Slot {
    Free,
    Pending(Tag, u32),
    Captured(Tag, Captured),
}
/// Periods of one endpoint in one mapping. The allocator supports one to
/// 64 simultaneous periods. A captured slot stays reserved until
/// [`Self::release`], flush or close.
#[must_use]
pub struct Stream<D, const N: usize> {
    mapping: Mapping<D>,
    instance: u32,
    direction: Direction,
    period: u32,
    stride: usize,
    frame: u32,
    tags: TagSet<u64>,
    slots: [Slot; N],
}
impl<D: DmaBuffer, const N: usize> Stream<D, N> {
    /// Reserve equal periods for one endpoint instance. `frame` is the
    /// size of one PCM frame, or 1 for compressed data. Periods start on
    /// 64 bytes so that no two share a cache line.
    pub fn new(
        buffer: D,
        instance: u32,
        direction: Direction,
        period: u32,
        frame: u32,
    ) -> Result<Self> {
        if !(1..=64).contains(&N) || period == 0 || frame == 0 || !period.is_multiple_of(frame) {
            return Err(PERIOD);
        }
        let stride = (period as usize)
            .checked_next_multiple_of(64)
            .ok_or(PERIOD)?;
        if stride.checked_mul(N).is_none_or(|n| n > buffer.len()) {
            return Err(MEMORY);
        }
        if instance == 0 {
            return Err(ENDPOINT);
        }
        Ok(Self {
            mapping: Mapping::new(buffer, 0)?,
            instance,
            direction,
            period,
            stride,
            frame,
            tags: TagSet::with_count(N as u32),
            slots: [Slot::Free; N],
        })
    }
    /// Endpoint module instance.
    pub const fn instance(&self) -> u32 {
        self.instance
    }
    /// Data direction.
    pub const fn direction(&self) -> Direction {
        self.direction
    }
    /// Period capacity in bytes.
    pub const fn period(&self) -> u32 {
        self.period
    }
    /// Confirmed map handle.
    pub const fn handle(&self) -> Option<Handle> {
        self.mapping.handle()
    }
    /// Number of in-flight and unconsumed periods.
    pub fn occupied(&self) -> u32 {
        self.tags.len()
    }
    /// Return storage after a successful close or a confirmed reset.
    pub fn into_buffer(self) -> core::result::Result<D, Self> {
        if self.mapping.assigned() {
            Err(self)
        } else {
            Ok(self.mapping.buffer)
        }
    }
    /// Register the buffer with the DSP. May be repeated after a failure.
    pub async fn open<P: Packet + ?Sized, H: Hal + ?Sized>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
    ) -> Result<()> {
        self.mapping.ensure(h, c).await?;
        Ok(())
    }
    fn buffer(&self, map: Handle, slot: u8, bytes: u32) -> Buffer {
        Buffer {
            address: self.mapping.region().address + (usize::from(slot) * self.stride) as u64,
            map,
            bytes,
        }
    }
    /// Queue one playback period. None means that no slot or no transport
    /// space is free. Retry after making progress.
    pub fn try_write<P: Packet + ?Sized, H: Barrier + Diag + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
        src: &[u8],
        mark: Mark,
    ) -> Result<Option<Tag>> {
        if self.direction != Direction::Playback {
            return Err(DIRECTION);
        }
        let n = u32::try_from(src.len()).map_err(|_| PERIOD)?;
        self.submit(h, c, graph, n, Some((src, mark)))
    }
    /// Lend one whole capture period. None means backpressure.
    pub fn try_read<P: Packet + ?Sized, H: Barrier + Diag + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
    ) -> Result<Option<Tag>> {
        if self.direction != Direction::Capture {
            return Err(DIRECTION);
        }
        self.submit(h, c, graph, self.period, None)
    }
    fn submit<P: Packet + ?Sized, H: Barrier + Diag + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
        n: u32,
        write: Option<(&[u8], Mark)>,
    ) -> Result<Option<Tag>> {
        c.checked(h)?;
        graph.transfers(self.instance, c.channel())?;
        let map = self.mapping.checked(c)?;
        if n == 0 || n > self.period || !n.is_multiple_of(self.frame) {
            return Err(PERIOD);
        }
        let Some(slot) = self.tags.reserve() else {
            return Ok(None);
        };
        let offset = usize::from(slot) * self.stride;
        let buffer = self.buffer(map, slot, n);
        let instance = self.instance;
        let sent = if let Some((src, mark)) = write {
            self.mapping.buffer.write_bytes(offset, src);
            self.mapping.buffer.sync_for_device(offset, src.len());
            h.fence(Fence::DmaWrite);
            let flags = match mark.timestamp {
                Some(_) => mark.flags | Flags::TIMESTAMP,
                None => mark.flags,
            };
            c.try_data(
                h,
                &data::Write {
                    instance,
                    buffer,
                    timestamp: mark.timestamp.unwrap_or(0),
                    flags,
                },
            )
        } else {
            self.mapping.buffer.sync_for_device(offset, n as usize);
            h.fence(Fence::DmaWrite);
            c.try_data(h, &data::Read { instance, buffer })
        };
        if let Ok(Some(ticket)) = sent {
            let tag = Tag {
                slot,
                token: ticket.header.token,
            };
            self.slots[usize::from(slot)] = Slot::Pending(tag, n);
            return Ok(Some(tag));
        }
        // A failed transport revokes the channel. Its mapping stays
        // assigned, so the period is safe without a reservation.
        self.tags.release(slot);
        sent.map(|_| None)
    }
    /// Match a notice to this stream and take back the period. Unrelated
    /// notices and duplicates return None. A malformed answer to an active
    /// period keeps the reservation until flush, close or reset.
    pub fn complete<B: Barrier + ?Sized>(
        &mut self,
        h: &B,
        c: &Controller<'_>,
        notice: Notice,
    ) -> Result<Option<Completion>> {
        let event = matches!(
            notice.payload,
            Payload::Event(..) | Payload::Data(data::Notice::Rendered { .. })
        );
        if event || notice.header.source.port != self.instance {
            return Ok(None);
        }
        let map = self.mapping.current(c)?;
        if notice.generation != c.generation() {
            return Err(PEER);
        }
        let Some((tag, n)) = self.slots.iter().find_map(|s| match s {
            Slot::Pending(t, n) if t.token == notice.header.token => Some((*t, *n)),
            _ => None,
        }) else {
            return Ok(None);
        };
        let expected = self.buffer(map, tag.slot, n);
        let (status, capture) = match_reply(self.direction, expected, notice.payload)?;
        if capture.is_some_and(|c| !c.bytes.is_multiple_of(self.frame)) {
            return Err(MISMATCH);
        }
        let slot = usize::from(tag.slot);
        let bytes = if let Some(got) = capture {
            h.fence(Fence::DmaRead);
            self.mapping
                .buffer
                .sync_for_cpu(slot * self.stride, n as usize);
            self.slots[slot] = Slot::Captured(tag, got);
            got.bytes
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
    /// Details of a captured period until its release.
    pub fn capture(&self, tag: Tag) -> Result<Captured> {
        match self.slots.get(usize::from(tag.slot)) {
            Some(Slot::Captured(current, got)) if *current == tag => Ok(*got),
            _ => Err(SLOT),
        }
    }
    /// Copy captured bytes from an offset relative to the first valid one.
    pub fn copy(&self, tag: Tag, offset: u32, dst: &mut [u8]) -> Result<usize> {
        let got = self.capture(tag)?;
        let left = got.bytes.checked_sub(offset).ok_or(RANGE)?;
        let n = dst.len().min(left as usize);
        let base = usize::from(tag.slot) * self.stride + (got.offset + offset) as usize;
        self.mapping.buffer.read_bytes(base, &mut dst[..n]);
        Ok(n)
    }
    /// Hand a captured period back to the allocator.
    pub fn release(&mut self, tag: Tag) -> Result<()> {
        self.capture(tag)?;
        self.slots[usize::from(tag.slot)] = Slot::Free;
        self.tags.release(tag.slot);
        Ok(())
    }
    fn discard(&mut self) {
        self.slots.fill(Slot::Free);
        self.tags.take_all();
    }
    /// Flush the whole prepared or stopped graph and take back all
    /// periods. A late completion carries an old token and cannot free a
    /// new period. Flush every stream of the graph before reuse.
    pub async fn flush<P: Packet + ?Sized, H: Hal + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &mut Graph<'_, G>,
    ) -> Result<()> {
        if !graph.owns(self.instance) {
            return Err(ENDPOINT);
        }
        graph.flush(h, c).await?;
        h.fence(Fence::DmaRead);
        self.mapping
            .buffer
            .sync_for_cpu(0, self.mapping.buffer.len());
        self.discard();
        Ok(())
    }
    /// Unregister the buffer. Refused while periods are out and the graph
    /// still exists.
    pub async fn close<P: Packet + ?Sized, H: Hal + ?Sized, const G: usize>(
        &mut self,
        h: &H,
        c: &mut Client<'_, '_, P>,
        graph: &Graph<'_, G>,
    ) -> Result<()> {
        if !graph.owns(self.instance) {
            return Err(ENDPOINT);
        }
        if graph.active() && self.occupied() != 0 {
            return Err(BUSY);
        }
        self.discard();
        self.mapping.clear(h, c).await
    }
    /// Recover the buffer after [`Controller::after_reset`].
    pub fn recover<B: Barrier + ?Sized>(&mut self, h: &B, c: &Controller<'_>) -> Result<()> {
        self.mapping.recover(h, c)?;
        self.discard();
        Ok(())
    }
}
/// Status and capture details of the answer to one lent buffer.
fn match_reply(
    direction: Direction,
    lent: Buffer,
    payload: Payload,
) -> Result<(u32, Option<Captured>)> {
    let same = |address: u64, map: u32| address == lent.address && map == lent.map.get();
    match (direction, payload) {
        (
            Direction::Playback,
            Payload::Data(data::Notice::Written {
                address,
                map,
                status,
            }),
        ) if same(address, map) => Ok((status, None)),
        (
            Direction::Capture,
            Payload::Data(data::Notice::Read {
                address,
                map,
                status,
                data,
            }),
        ) if same(address, map) => {
            if status != 0 {
                return Ok((status, None));
            }
            if data
                .offset
                .checked_add(data.bytes)
                .is_none_or(|end| end > lent.bytes)
            {
                return Err(MISMATCH);
            }
            Ok((0, Some(data)))
        }
        (Direction::Playback, Payload::Rejected(op, status))
            if op == data::DATA_CMD_WR_SH_MEM_EP_DATA_BUFFER_V2 =>
        {
            Ok((status, None))
        }
        (Direction::Capture, Payload::Rejected(op, status))
            if op == data::DATA_CMD_RD_SH_MEM_EP_DATA_BUFFER_V2 =>
        {
            Ok((status, None))
        }
        _ => Err(MISMATCH),
    }
}
#[cfg(kani)]
#[kani::proof]
fn captured_ranges_stay_inside_the_lent_buffer() {
    let lent = Buffer {
        address: kani::any(),
        map: Handle::new(7).unwrap(),
        bytes: kani::any(),
    };
    let notice = data::Notice::Read {
        address: kani::any(),
        map: kani::any(),
        status: kani::any(),
        data: Captured {
            bytes: kani::any(),
            offset: kani::any(),
            timestamp: 0,
            flags: Flags(0),
            frames: 0,
        },
    };
    let direction = if kani::any() {
        Direction::Capture
    } else {
        Direction::Playback
    };
    let data::Notice::Read { address, map, .. } = notice else {
        unreachable!()
    };
    match match_reply(direction, lent, Payload::Data(notice)) {
        Ok((status, got)) => {
            assert!(direction == Direction::Capture && address == lent.address && map == 7);
            assert_eq!(status == 0, got.is_some());
            if let Some(got) = got {
                assert!(u64::from(got.offset) + u64::from(got.bytes) <= u64::from(lent.bytes));
            }
        }
        Err(e) => assert_eq!(e, MISMATCH),
    }
}
