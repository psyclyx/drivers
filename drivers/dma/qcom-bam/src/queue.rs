//! System descriptor FIFOs. One entry is always left unused so the
//! hardware read offset can distinguish empty and full.
//!
//! linux: sps_bam.c, sps_bam_pipe_transfer_one, sps_bam_pipe_transfer,
//! sps_bam_pipe_get_iovec and bam_dma.c, bam_start_dma.
use crate::{
    Fault, Invalid, Result, Unsupported,
    regs::{self, Channel, Offset},
};
use dma::bam::{Completion, DESCRIPTOR_BYTES, Descriptor, Flags, Pipe};
use hw::{Barrier, DmaBuffer, Fence, Mmio, Segment};

/// DMA FIFO and the host's independent copy of submitted descriptors.
/// The length of `shadow` selects the hardware FIFO size. Producer
/// descriptors can be rewritten by the device while neighbors are in
/// use, so supply DMA-coherent storage or an equivalent provider.
pub struct Buffer<'a, D> {
    /// Mapped descriptor storage, eight-byte aligned.
    pub dma: D,
    /// Caller-owned metadata, one entry per FIFO slot.
    pub shadow: &'a mut [Descriptor],
}
impl<'a, D> Buffer<'a, D> {
    /// Wrap the two independent allocations.
    pub fn new(dma: D, shadow: &'a mut [Descriptor]) -> Self {
        Self { dma, shadow }
    }
}
impl<D: DmaBuffer> Buffer<'_, D> {
    pub(crate) fn range(&self, limit: u64) -> Result<Segment> {
        let count = self.shadow.len();
        let addr = self.dma.bus_addr();
        if !(2..=u16::MAX as usize / DESCRIPTOR_BYTES).contains(&count)
            || self.dma.len() < count * DESCRIPTOR_BYTES
            || !addr.is_aligned(8)
            || addr.0 >= limit
            || addr.0 + (count * DESCRIPTOR_BYTES) as u64 > limit
        {
            return Err(Invalid::Ring.into());
        }
        Ok(Segment::new(addr, (count * DESCRIPTOR_BYTES) as u32))
    }
}
pub(crate) fn overlaps(a: Segment, b: Segment) -> bool {
    !a.is_empty() && !b.is_empty() && a.addr.0 < b.end() && b.addr.0 < a.end()
}
/// Monotonic spans in a wrapping byte-indexed FIFO.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cursor {
    size: u16,
    head: u16,
    tail: u16,
}
impl Cursor {
    #[cfg(kani)]
    pub(crate) fn arbitrary() -> Self {
        let size: u16 = kani::any();
        let head: u16 = kani::any();
        let tail: u16 = kani::any();
        kani::assume(size >= 16 && size % 8 == 0);
        kani::assume(head < size && head % 8 == 0);
        kani::assume(tail < size && tail % 8 == 0);
        Self { size, head, tail }
    }

    /// FIFO length in bytes. Hardware slots are whole descriptors.
    #[must_use]
    pub const fn new(size: u16) -> Option<Self> {
        if size < 16 || !size.is_multiple_of(8) {
            None
        } else {
            Some(Self {
                size,
                head: 0,
                tail: 0,
            })
        }
    }
    const fn distance(self, end: u16) -> usize {
        let distance = if end >= self.head {
            end - self.head
        } else {
            self.size - self.head + end
        };
        distance as usize / DESCRIPTOR_BYTES
    }
    const fn next(self, off: u16) -> u16 {
        if off + 8 == self.size { 0 } else { off + 8 }
    }
    /// Number of entries owned by the device or awaiting reclamation.
    #[must_use]
    pub const fn pending(self) -> usize {
        self.distance(self.tail)
    }
    /// Number of slots available for a batch.
    #[must_use]
    pub const fn free(self) -> usize {
        self.size as usize / DESCRIPTOR_BYTES - 1 - self.pending()
    }
    /// Offset of the first unretired descriptor.
    #[must_use]
    pub const fn head(self) -> u16 {
        self.head
    }
    /// Offset of the next free descriptor.
    #[must_use]
    pub const fn tail(self) -> u16 {
        self.tail
    }
    /// Number of completed descriptors visible through a hardware offset.
    /// Reject out-of-range, unaligned and beyond-tail cursors.
    #[must_use]
    pub const fn completed(self, offset: u16) -> Option<usize> {
        if offset >= self.size || !offset.is_multiple_of(8) {
            return None;
        }
        let n = self.distance(offset);
        if n <= self.pending() { Some(n) } else { None }
    }
    /// Reserve one entry and return its byte offset.
    pub const fn push(&mut self) -> Option<u16> {
        if self.free() == 0 {
            return None;
        }
        let offset = self.tail;
        self.tail = self.next(offset);
        Some(offset)
    }
    /// Reclaim the oldest submitted entry.
    pub const fn pop(&mut self) -> Option<u16> {
        if self.pending() == 0 {
            return None;
        }
        let offset = self.head;
        self.head = self.next(offset);
        Some(offset)
    }
}

pub(crate) struct Queue<'a, D> {
    pub(crate) buffer: Buffer<'a, D>,
    pub(crate) range: Segment,
    pub(crate) cursor: Cursor,
    pub(crate) pipe: Pipe,
    pub(crate) regs: Channel,
    locked: bool,
}
impl<'a, D: DmaBuffer> Queue<'a, D> {
    pub(crate) fn new(
        buffer: Buffer<'a, D>,
        pipe: Pipe,
        regs: Channel,
        limit: u64,
    ) -> Result<Self> {
        let range = buffer.range(limit)?;
        let cursor = Cursor::new(range.len as u16).ok_or(Invalid::Ring)?;
        Ok(Self {
            buffer,
            range,
            cursor,
            pipe,
            regs,
            locked: false,
        })
    }
    pub(crate) fn reset(&mut self) {
        self.cursor.head = 0;
        self.cursor.tail = 0;
        self.locked = false;
        self.buffer.shadow.fill(Descriptor::EMPTY);
    }
    pub(crate) fn preflight(
        &self,
        batch: &[Descriptor],
        limit: u64,
        commands: bool,
        other: Segment,
    ) -> Result<bool> {
        if batch.is_empty() || batch.len() > self.cursor.free() {
            return Err(Invalid::Capacity.into());
        }
        let mut locked = self.locked;
        for &d in batch {
            d.validate(self.pipe).map_err(|_| Invalid::Descriptor)?;
            if d.segment.addr.0 >= limit
                || d.segment.end() > limit
                || overlaps(d.segment, self.range)
                || overlaps(d.segment, other)
            {
                return Err(Invalid::Address.into());
            }
            if d.flags.contains(Flags::CMD) && !commands {
                return Err(Unsupported::Command.into());
            }
            if d.flags.contains(Flags::LOCK) {
                if locked {
                    return Err(Invalid::Lock.into());
                }
                locked = true;
            } else if d.flags.contains(Flags::UNLOCK) {
                if !locked {
                    return Err(Invalid::Lock.into());
                }
                locked = false;
            }
        }
        Ok(locked)
    }
    pub(crate) fn publish<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: &impl Mmio,
        batch: &[Descriptor],
        locked: bool,
    ) -> Result<()> {
        let mut cursor = self.cursor;
        let mem = &mut self.buffer.dma;
        for &d in batch {
            let offset = usize::from(cursor.push().ok_or(Invalid::Capacity)?);
            let bytes = d.encode(self.pipe).map_err(|_| Invalid::Descriptor)?;
            self.buffer.shadow[offset / DESCRIPTOR_BYTES] = d;
            mem.write_bytes(offset, &bytes);
            mem.sync_for_device(offset, DESCRIPTOR_BYTES);
        }
        self.cursor = cursor;
        self.locked = locked;
        b.fence(Fence::DmaWrite);
        m.write(self.regs.event, Offset(u32::from(cursor.tail)));
        Ok(())
    }
    pub(crate) fn completed(&self, m: &impl Mmio) -> Result<usize> {
        let offset = regs::read(m, self.regs.cursor)?.get(Offset::DESC);
        self.cursor
            .completed(offset as u16)
            .ok_or_else(|| Fault::Cursor(offset).into())
    }
    pub(crate) fn poll<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        m: &impl Mmio,
    ) -> Result<Option<Completion>> {
        if self.completed(m)? == 0 {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let offset = usize::from(self.cursor.head());
        let slot = &mut self.buffer.shadow[offset / DESCRIPTOR_BYTES];
        let descriptor = *slot;
        let mem = &self.buffer.dma;
        mem.sync_for_cpu(offset, DESCRIPTOR_BYTES);
        let actual = if self.pipe == Pipe::Producer {
            let mut bytes = [0; DESCRIPTOR_BYTES];
            mem.read_bytes(offset, &mut bytes);
            let posted = Descriptor::decode(bytes);
            if posted.segment.addr != descriptor.segment.addr
                || posted.segment.len > descriptor.segment.len
                || posted
                    .flags
                    .intersects(Flags::CMD | Flags::LOCK | Flags::UNLOCK)
                || !posted.flags.valid()
            {
                return Err(Fault::Completion.into());
            }
            posted
        } else {
            descriptor
        };
        self.cursor.pop().ok_or(Fault::Completion)?;
        *slot = Descriptor::EMPTY;
        Ok(Some(Completion {
            descriptor,
            bytes: actual.segment.len as u16,
            flags: actual.flags,
        }))
    }
}
