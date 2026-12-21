//! Downlink ownership in fixed-ring and posted socket modes.
//!
//! linux: pktproc_get_pkt_from_ringbuf_mode, pktproc_get_pkt_from_sktbuf_mode,
//! pktproc_fill_data_addr_without_bm and pktproc_update_fore_ptr.
use crate::{
    Controller, Downlink, Fault, Geometry, Invalid, Result,
    wire::{advance, distance},
};
use cpif::pktproc::{FORE, REAR, Rx, RxFormat};
use hw::{Barrier, ByteSource, DmaBuffer, Fence, Segment};

#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct RxState {
    pub(crate) done: u32,
    pub(crate) posted: u32,
    pub(crate) observed: u32,
    pub(crate) sequence: u64,
}
impl RxState {
    pub(crate) fn position(self, generation: u64, queue: u8) -> Result<crate::port::Position> {
        // Reject exhaustion before a receive callback can change a splitter.
        if self.sequence == u64::MAX {
            return Err(Invalid::State.into());
        }
        Ok(crate::port::Position {
            generation,
            queue,
            sequence: self.sequence,
        })
    }
    pub(crate) fn consume(&mut self, count: u32) -> Result<()> {
        self.sequence = self.sequence.checked_add(1).ok_or(Invalid::State)?;
        self.done = advance(self.done, 1, count);
        Ok(())
    }
    pub(crate) fn observe(&mut self, peer: u32, count: u32, format: RxFormat) -> Result<u32> {
        let available = distance(self.done, peer, count);
        if available < distance(self.done, self.observed, count)
            || (format == RxFormat::Socket && available > distance(self.done, self.posted, count))
        {
            return Err(Fault::Cursor(peer).into());
        }
        self.observed = peer;
        Ok(available)
    }
}
/// Borrowed view over one complete shared slot. A coalesced continuation
/// may contain only transport payload. Inspect the descriptor flags.
pub struct View<'a, D> {
    memory: &'a D,
    offset: usize,
    descriptor: Rx,
    pub(crate) position: crate::port::Position,
}
impl<D: DmaBuffer> View<'_, D> {
    /// Completion fields as published by the peer.
    pub const fn descriptor(&self) -> Rx {
        self.descriptor
    }
    /// Host bus address and length of the shared slot. Consume before
    /// returning from [`Controller::receive`] or releasing the queue.
    pub fn segment(&self) -> Segment {
        Segment::new(
            self.memory.bus_addr_at(self.offset),
            u32::from(self.descriptor.length),
        )
    }
    /// Copy the payload, leaving any bytes after it unchanged.
    pub fn copy(&self, dst: &mut [u8]) -> Result<usize> {
        let n = self.len();
        self.read_into(0, dst.get_mut(..n).ok_or(Invalid::Buffer(n))?);
        Ok(n)
    }
}
impl<D: DmaBuffer> ByteSource for View<'_, D> {
    fn len(&self) -> usize {
        self.descriptor.length as usize
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        assert!(offset <= self.len() && dst.len() <= self.len() - offset);
        self.memory.read_bytes(self.offset + offset, dst);
    }
}
impl<D: DmaBuffer> Controller<D> {
    fn downlink(&self, index: u8) -> Result<(Downlink, Geometry)> {
        self.running()?;
        self.config
            .rx
            .zip(self.layout.rx(index))
            .ok_or_else(|| Invalid::Queue(index).into())
    }
    fn offer(&mut self, rx: Downlink, q: Geometry, slot: u32) -> Result<()> {
        let off = q.buffer(slot) + usize::from(rx.front);
        self.mem.sync_for_device(off, usize::from(q.limit));
        self.describe_offer(rx, q, slot)
    }
    pub(crate) fn describe_offer(&mut self, rx: Downlink, q: Geometry, slot: u32) -> Result<()> {
        let off = q.buffer(slot) + usize::from(rx.front);
        let bytes = Rx::offer(self.config.base + off as u64, slot, q.count).map_err(Fault::Wire)?;
        let desc = q.descriptor(slot);
        self.mem.write_bytes(desc, &bytes);
        self.mem.sync_for_device(desc, bytes.len());
        Ok(())
    }
    pub(crate) fn post_initial(
        &mut self,
        b: &(impl Barrier + ?Sized),
        rx: Downlink,
        index: u8,
    ) -> Result<()> {
        let q = self.layout.rx(index).ok_or(Invalid::Queue(index))?;
        let n = q.count - rx.reserve;
        for slot in 0..n {
            self.offer(rx, q, slot)?;
        }
        self.down[usize::from(index)].posted = n;
        self.commit(b, q.info as usize + FORE, n);
        Ok(())
    }
    /// Number of completed entries including the one available to peek.
    /// Uses only the peer's cursor and locally tracked ownership bounds.
    pub fn available(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<u32> {
        let (rx, q) = self.downlink(index)?;
        let peer = if rx.format == RxFormat::Ring {
            FORE
        } else {
            REAR
        };
        let cursor = self.observe(b, q.info as usize + peer, q.count)?;
        self.down[usize::from(index)].observe(cursor, q.count, rx.format)
    }
    pub(crate) fn completion_descriptor(
        &self,
        rx: Downlink,
        q: Geometry,
        done: u32,
    ) -> Result<(Rx, usize)> {
        let desc = q.descriptor(done);
        let mut bytes = [0; 24];
        let block = &mut bytes[..q.stride as usize];
        self.mem.sync_for_cpu(desc, block.len());
        self.mem.read_bytes(desc, block);
        let d = Rx::parse(rx.format, block).map_err(Fault::Wire)?;
        if d.length == 0 || d.length > q.limit {
            return Err(Fault::Length(d.length).into());
        }
        if !self.config.accepts(d.channel) {
            return Err(Fault::Channel(d.channel).into());
        }
        let offset = match rx.format {
            RxFormat::Socket => {
                let offset = q.buffer(done) + usize::from(rx.front);
                if d.address != self.config.base + offset as u64 {
                    return Err(Fault::Address(d.address).into());
                }
                offset
            }
            RxFormat::Ring => {
                let start = self.config.base + u64::from(q.buffers);
                if d.address < start
                    || d.address + u64::from(d.length) > start + u64::from(q.capacity)
                {
                    return Err(Fault::Address(d.address).into());
                }
                (d.address - self.config.base) as usize
            }
        };
        Ok((d, offset))
    }
    fn completion(&self, rx: Downlink, q: Geometry, index: u8) -> Result<View<'_, D>> {
        let state = self.down[usize::from(index)];
        let position = state.position(self.generation, index)?;
        let (d, offset) = self.completion_descriptor(rx, q, state.done)?;
        self.mem.sync_for_cpu(offset, d.length as usize);
        Ok(View {
            memory: &self.mem,
            offset,
            descriptor: d,
            position,
        })
    }
    /// Inspect the next slot without transferring ownership back to the
    /// modem. A malformed completion cannot direct a read outside its queue.
    pub fn peek(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<Option<View<'_, D>>> {
        if self.available(b, index)? == 0 {
            return Ok(None);
        }
        let (rx, q) = self.downlink(index)?;
        Ok(Some(self.completion(rx, q, index)?))
    }
    fn release(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<()> {
        let (rx, q) = self.downlink(index)?;
        let mut cursor = self.down[usize::from(index)];
        cursor.consume(q.count)?;
        b.fence(Fence::Full);
        match rx.format {
            RxFormat::Ring => self.commit(b, q.info as usize + REAR, cursor.done),
            RxFormat::Socket => {
                self.offer(rx, q, cursor.posted)?;
                cursor.posted = advance(cursor.posted, 1, q.count);
                self.commit(b, q.info as usize + FORE, cursor.posted);
            }
        }
        self.down[usize::from(index)] = cursor;
        Ok(())
    }
    /// Consume one slot. Callback failure leaves it queued. The view
    /// ends before a release fence and any new receive offer.
    pub fn receive<R>(
        &mut self,
        b: &(impl Barrier + ?Sized),
        index: u8,
        f: impl FnOnce(View<'_, D>) -> Result<R>,
    ) -> Result<Option<R>> {
        let Some(view) = self.peek(b, index)? else {
            return Ok(None);
        };
        let (off, len) = (view.offset, view.len());
        let answer = f(view)?;
        self.mem.sync_for_device(off, len);
        self.release(b, index)?;
        Ok(Some(answer))
    }
    /// Drop one completion without trusting any address or length fields.
    /// Use this after a malformed descriptor, resetting any partial
    /// [`crate::Splitter`] state for that queue.
    pub fn discard(&mut self, b: &(impl Barrier + ?Sized), index: u8) -> Result<bool> {
        if self.available(b, index)? == 0 {
            return Ok(false);
        }
        self.release(b, index)?;
        Ok(true)
    }
}
