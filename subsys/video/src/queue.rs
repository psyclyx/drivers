//! Stateful codec queue ownership. Firmware can delay an input
//! acknowledgement or keep a decoded picture as a reference after
//! displaying it. CPU delivery and reference retirement are separate.
//!
//! linux: exynos/mfc/mfc_queue.c and mfc_core_isr.c release handling,
//! msm/vidc/msm_vidc_common.c buffer-done and release-reference paths.
use crate::{Arena, Error, Memory, Mode, Result, Span};
use hw::{Barrier, DmaBuffer, Fence, Segment};

/// Ports follow data flow into and out of the codec.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Port {
    /// Frames or stream chunks consumed by the engine.
    Input,
    /// Frames or stream chunks produced by the engine.
    Output,
}

/// Restricted interface shared by codec sessions.
pub trait Session<const N: usize> {
    /// Type of the two queue mappings.
    type Buffer: Memory;
    /// Stream direction and codec.
    fn mode(&self) -> Mode;
    /// Borrow only the CPU side of one queue.
    fn frames(&mut self, port: Port) -> Client<'_, Self::Buffer, N>;
}

/// Application identity and presentation timestamp.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Tag {
    /// Application-provided picture or input identifier.
    pub id: u32,
    /// Presentation timestamp in microseconds.
    pub time_us: u64,
}

impl Tag {
    /// Associate a timestamp with an application identifier.
    pub const fn new(id: u32, time_us: u64) -> Self {
        Self { id, time_us }
    }
}

/// A unique reservation in one queue. A hardware slot can be reused
/// only after the previous ticket expires.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    generation: u64,
    base: u32,
    index: u8,
}

impl Ticket {
    /// Hardware slot index, below 64.
    pub const fn index(self) -> usize {
        self.index as usize
    }
    /// One-hot bit used in hardware display and reference masks.
    pub const fn bit(self) -> u64 {
        1u64 << self.index
    }
    /// Sequence number within this queue, preserved across reset.
    pub const fn generation(self) -> u64 {
        self.generation
    }
}

/// Current ownership of one reserved frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Ownership {
    /// CPU may fill or cancel.
    Staged,
    /// Published to the device. No CPU access.
    Device,
    /// Completed and visible to the CPU.
    Ready {
        /// Hardware may still read the picture as a reference.
        retained: bool,
    },
    /// Client released the picture while the codec held a read reference.
    Reference,
}

impl Ownership {
    /// Firmware still has permission to read this allocation.
    pub const fn retained(self) -> bool {
        matches!(self, Self::Ready { retained: true } | Self::Reference)
    }
}

/// Stable description of a live frame at one point in time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Frame {
    /// Slot and generation.
    pub ticket: Ticket,
    /// Entire DMA allocation for this frame.
    pub segment: Segment,
    /// Current owner.
    pub ownership: Ownership,
    /// Application identifier and timestamp, updated on delivery.
    pub tag: Tag,
    /// Byte range of valid returned data within the frame allocation.
    /// Empty until completion. A valid completion can also be empty.
    pub payload: Span,
}

/// Restorable metadata, kept separate from the DMA mapping.
pub struct QueueState<const N: usize> {
    arena: Arena,
    protected: bool,
    alignment: u32,
    next: u64,
    slots: [Option<Frame>; N],
}

impl<const N: usize> QueueState<N> {
    /// DMA window used when the state was built.
    pub const fn arena(&self) -> Arena {
        self.arena
    }
    /// Required alignment of each allocation and its size.
    pub const fn alignment(&self) -> u32 {
        self.alignment
    }
    /// Snapshot of one index if occupied.
    #[inline]
    pub fn at(&self, index: usize) -> Option<Frame> {
        self.slots.get(index).copied().flatten()
    }
    /// Resolve a live ticket, checking both its arena and its generation.
    #[inline]
    pub fn frame(&self, t: Ticket) -> Result<Frame> {
        self.at(t.index())
            .filter(|f| f.ticket == t)
            .ok_or(Error::Stale)
    }
    /// Iterate over live slots in hardware order.
    #[inline]
    pub fn frames(&self) -> impl Iterator<Item = Frame> + '_ {
        self.slots.iter().copied().flatten()
    }
    /// Find a slot by exact base address in a firmware completion.
    #[inline]
    pub fn find(&self, address: u32) -> Option<Frame> {
        self.frames()
            .find(|f| f.segment.addr.0 == u64::from(address))
    }
    /// All hardware slots currently occupied.
    #[inline]
    pub fn occupied(&self) -> u64 {
        self.frames().fold(0, |mask, f| mask | f.ticket.bit())
    }
    /// Frames submitted but still awaiting completion.
    #[inline]
    pub fn pending(&self) -> u64 {
        self.frames()
            .filter(|f| f.ownership == Ownership::Device)
            .fold(0, |mask, f| mask | f.ticket.bit())
    }
    /// Completed pictures still held as read-only codec references.
    #[inline]
    pub fn retained(&self) -> u64 {
        self.frames()
            .filter(|f| f.ownership.retained())
            .fold(0, |mask, f| mask | f.ticket.bit())
    }

    fn reserve(&mut self, span: Span, tag: Tag) -> Result<Ticket> {
        let segment = self.arena.resolve(span)?;
        if !(segment.addr.0 as u32).is_multiple_of(self.alignment)
            || !segment.len.is_multiple_of(self.alignment)
        {
            return Err(Error::Buffer);
        }
        if self
            .frames()
            .any(|f| f.segment.addr.0 < segment.end() && segment.addr.0 < f.segment.end())
        {
            return Err(Error::Overlap);
        }
        let index = self
            .slots
            .iter()
            .position(Option::is_none)
            .ok_or(Error::Capacity)?;
        let generation = self.next.checked_add(1).ok_or(Error::Exhausted)?;
        let ticket = Ticket {
            generation,
            base: self.arena.base(),
            index: index as u8,
        };
        self.next = generation;
        self.slots[index] = Some(Frame {
            ticket,
            segment,
            ownership: Ownership::Staged,
            tag,
            payload: Span::default(),
        });
        Ok(ticket)
    }

    fn expect(&self, t: Ticket, ownership: Ownership) -> Result<Frame> {
        let f = self.frame(t)?;
        if f.ownership != ownership {
            return Err(Error::Ownership);
        }
        Ok(f)
    }

    fn offset(&self, f: Frame) -> usize {
        (f.segment.addr.0 - self.arena.segment().addr.0) as usize
    }

    fn finish(&mut self, t: Ticket, payload: Span, tag: Tag, retained: bool) -> Result<Frame> {
        let mut f = self.expect(t, Ownership::Device)?;
        if !payload.fits(f.segment.len) {
            return Err(Error::Buffer);
        }
        f.payload = payload;
        f.tag = tag;
        f.ownership = Ownership::Ready { retained };
        self.slots[t.index()] = Some(f);
        Ok(f)
    }

    fn release(&mut self, t: Ticket) -> Result<()> {
        let mut f = self.frame(t)?;
        self.slots[t.index()] = match f.ownership {
            Ownership::Ready { retained: false } => None,
            Ownership::Ready { retained: true } => {
                f.ownership = Ownership::Reference;
                Some(f)
            }
            _ => return Err(Error::Ownership),
        };
        Ok(())
    }

    fn unpin(&mut self, t: Ticket) -> Result<()> {
        let mut f = self.frame(t)?;
        self.slots[t.index()] = match f.ownership {
            Ownership::Reference => None,
            Ownership::Ready { retained: true } => {
                f.ownership = Ownership::Ready { retained: false };
                Some(f)
            }
            _ => return Err(Error::Ownership),
        };
        Ok(())
    }
}

/// An allocation-free DMA frame queue with at most 64 live slots.
pub struct Queue<D, const N: usize> {
    buffer: D,
    state: QueueState<N>,
}

impl<D: Memory, const N: usize> Queue<D, N> {
    /// Start an empty queue over a dedicated DMA mapping.
    pub fn new(buffer: D, alignment: u32) -> Result<Self> {
        if N == 0 || N > 64 {
            return Err(Error::Capacity);
        }
        let arena = Arena::of(&buffer)?;
        let protected = buffer.is_protected();
        if !alignment.is_power_of_two() || alignment > arena.bytes() {
            return Err(Error::Buffer);
        }
        Ok(Self {
            buffer,
            state: QueueState {
                arena,
                protected,
                alignment,
                next: 0,
                slots: [None; N],
            },
        })
    }

    /// Restore a mapping and the state returned by [`Self::into_parts`].
    /// The caller must preserve the original mapping and its contents.
    pub fn from_parts(buffer: D, state: QueueState<N>) -> Result<Self> {
        if buffer.is_protected() != state.protected || Arena::of(&buffer)? != state.arena {
            return Err(Error::Buffer);
        }
        Ok(Self { buffer, state })
    }

    /// Transfer the queue intact. Device ownership of live slots continues.
    pub fn into_parts(self) -> (D, QueueState<N>) {
        (self.buffer, self.state)
    }

    /// Reclaim the mapping after external DMA quiescence.
    pub fn into_buffer(self) -> D {
        self.buffer
    }

    /// View occupancy, ownership and bus ranges.
    #[inline]
    pub const fn state(&self) -> &QueueState<N> {
        &self.state
    }

    /// Restrict access to client operations.
    #[inline]
    pub fn client(&mut self) -> Client<'_, D, N> {
        Client(self)
    }

    /// Lend the exact extent of a device-owned frame to a second,
    /// hardware-synchronized engine. The exclusive borrow keeps the
    /// queue from completing or recycling this slot. The device route
    /// must already coordinate DMA access to the shared range.
    ///
    /// This low-level operation is unavailable through [Client].
    /// Use only after publishing the frame to the consumer. Quiesce
    /// the producer before returning the view, keep the mapping
    /// pinned, and avoid CPU access while the frame is active.
    #[inline]
    pub fn device_view(&mut self, t: Ticket) -> Result<hw::dma::View<'_, D>>
    where
        D: DmaBuffer,
    {
        let frame = self.state.expect(t, Ownership::Device)?;
        let offset = self.state.offset(frame);
        hw::dma::View::new(&mut self.buffer, offset, frame.segment.len as usize)
            .ok_or(Error::Buffer)
    }

    /// Check a request without changing ownership. Drivers can preflight
    /// all involved queues before publishing any of them.
    #[inline]
    pub fn staged(&self, t: Ticket) -> Result<Frame> {
        self.state.expect(t, Ownership::Staged)
    }

    /// Make a staged frame visible before issuing the firmware doorbell.
    #[inline]
    pub fn publish<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Result<Segment> {
        let mut f = self.staged(t)?;
        self.buffer
            .clean(self.state.offset(f), f.segment.len as usize);
        b.fence(Fence::DmaWrite);
        f.ownership = Ownership::Device;
        self.state.slots[t.index()] = Some(f);
        Ok(f.segment)
    }

    /// Retire a device operation. Verify firmware ownership and the slot
    /// identity first. A retained output is visible to the CPU read-only.
    #[inline]
    pub fn complete<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        payload: Span,
        tag: Tag,
        retained: bool,
    ) -> Result<Frame> {
        let f = self.state.finish(t, payload, tag, retained)?;
        b.fence(Fence::DmaRead);
        self.buffer
            .invalidate(self.state.offset(f), f.segment.len as usize);
        Ok(f)
    }

    /// Undo publication only after the driver has established that the
    /// hardware cannot touch this frame. The same ticket can be retried.
    #[inline]
    pub fn withdraw<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Result<()> {
        let mut f = self.state.expect(t, Ownership::Device)?;
        b.fence(Fence::DmaRead);
        self.buffer
            .invalidate(self.state.offset(f), f.segment.len as usize);
        f.ownership = Ownership::Staged;
        self.state.slots[t.index()] = Some(f);
        Ok(())
    }

    /// Present a read-only reference again, as for VP9 show-existing-frame.
    /// If the client still owns a read lease, return the same ticket and
    /// `false`. The client must release that ticket only once. A released
    /// reference receives a fresh ticket and tag, returning `true`.
    /// Firmware may not have modified the pixels since first presentation.
    #[inline]
    pub fn present_reference(&mut self, t: Ticket, tag: Tag) -> Result<(Ticket, bool)> {
        let mut frame = self.state.frame(t)?;
        match frame.ownership {
            Ownership::Ready { retained: true } => return Ok((t, false)),
            Ownership::Reference => {}
            _ => return Err(Error::Ownership),
        }
        let generation = self.state.next.checked_add(1).ok_or(Error::Exhausted)?;
        self.state.next = generation;
        frame.ticket.generation = generation;
        frame.tag = tag;
        frame.ownership = Ownership::Ready { retained: true };
        self.state.slots[t.index()] = Some(frame);
        Ok((frame.ticket, true))
    }

    /// Queue a released reference as a new destination. The firmware must
    /// itself delay the write until its last read. No CPU access happened
    /// since the release, so the cache needs no maintenance. The old ticket
    /// expires.
    #[inline]
    pub fn resubmit<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Result<Ticket> {
        let mut frame = self.state.expect(t, Ownership::Reference)?;
        let generation = self.state.next.checked_add(1).ok_or(Error::Exhausted)?;
        self.state.next = generation;
        frame.ticket.generation = generation;
        frame.ownership = Ownership::Device;
        frame.payload = Span::default();
        self.state.slots[t.index()] = Some(frame);
        b.fence(Fence::DmaWrite);
        Ok(frame.ticket)
    }

    /// Apply a codec release-reference notification for one ticket.
    #[inline]
    pub fn unpin(&mut self, t: Ticket) -> Result<()> {
        self.state.unpin(t)
    }

    /// Release completed read-only pictures absent from a hardware
    /// reference mask. Return the bits for which a reference was dropped.
    pub fn update_references(&mut self, used: u64) -> Result<u64> {
        let dropped = self.state.retained() & !used;
        let mut pending = dropped;
        while pending != 0 {
            let i = pending.trailing_zeros() as usize;
            let f = self.state.at(i).ok_or(Error::Stale)?;
            self.unpin(f.ticket)?;
            pending &= pending - 1;
        }
        Ok(dropped)
    }

    /// Revoke every ticket after a successful device reset or flush.
    /// Sequence numbers continue increasing across the reset.
    pub fn reset<B: Barrier + ?Sized>(&mut self, b: &B) {
        b.fence(Fence::DmaRead);
        self.buffer.invalidate(0, self.buffer.bytes());
        self.state.slots.fill(None);
    }
}

/// Borrowed client-side queue. No device-ownership transitions are
/// exposed here.
pub struct Client<'a, D, const N: usize>(&'a mut Queue<D, N>);

impl<D: Memory, const N: usize> Client<'_, D, N> {
    /// Inspect the queue without changing it.
    pub const fn state(&self) -> &QueueState<N> {
        &self.0.state
    }

    /// Reserve a distinct subrange of the queue's arena.
    #[inline]
    pub fn reserve(&mut self, span: Span, tag: Tag) -> Result<Ticket> {
        self.0.state.reserve(span, tag)
    }

    /// Abandon an unsubmitted reservation.
    #[inline]
    pub fn cancel(&mut self, t: Ticket) -> Result<()> {
        self.0.staged(t)?;
        self.0.state.slots[t.index()] = None;
        Ok(())
    }

    /// Stage input bytes. Cache maintenance and ordering are immediate
    /// so another session can issue a control command before submission.
    #[inline]
    pub fn write<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        t: Ticket,
        offset: u32,
        src: &[u8],
    ) -> Result<()>
    where
        D: crate::Mappable,
    {
        let f = self.0.staged(t)?;
        if !Span::new(offset, u32::try_from(src.len()).map_err(|_| Error::Buffer)?)
            .fits(f.segment.len)
        {
            return Err(Error::Buffer);
        }
        let pos = self.0.state.offset(f) + offset as usize;
        let mapping = self.0.buffer.mapping_mut().ok_or(Error::Ownership)?;
        mapping.write_bytes(pos, src);
        mapping.sync_for_device(pos, src.len());
        b.fence(Fence::DmaWrite);
        Ok(())
    }

    /// Read bytes relative to a delivered payload. Reacquire cache
    /// visibility after any intervening device commands.
    #[inline]
    pub fn read<B: Barrier + ?Sized>(
        &self,
        b: &B,
        t: Ticket,
        offset: u32,
        dst: &mut [u8],
    ) -> Result<()>
    where
        D: crate::Mappable,
    {
        let f = self.0.state.frame(t)?;
        if !matches!(f.ownership, Ownership::Ready { .. }) {
            return Err(Error::Ownership);
        }
        if !Span::new(offset, u32::try_from(dst.len()).map_err(|_| Error::Buffer)?)
            .fits(f.payload.len)
        {
            return Err(Error::Buffer);
        }
        let pos = self.0.state.offset(f) + f.payload.offset as usize + offset as usize;
        let mapping = self.0.buffer.mapping().ok_or(Error::Ownership)?;
        b.fence(Fence::DmaRead);
        mapping.sync_for_cpu(pos, dst.len());
        mapping.read_bytes(pos, dst);
        Ok(())
    }

    /// Give up the completed frame. A firmware-held picture remains
    /// reserved until the matching release notification.
    #[inline]
    pub fn release(&mut self, t: Ticket) -> Result<()> {
        self.0.state.release(t)
    }
}
