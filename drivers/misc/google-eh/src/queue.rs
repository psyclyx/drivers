//! Type-zero descriptor ring and the associated page output pool.
//! linux: absences of work and ring fullness use colored indices in
//! fifo_full, update_fifo_write_index and eh_process_completed_descriptor.
use crate::{
    DESCRIPTOR, Error, Fault, Invalid, Layout, Outcome, PAGE, Result,
    regs::{CDESC_CTRL, CDESC_WRIDX, HALTED, status},
    wire,
};
use hw::{Barrier, ConstShift, DescRing, DmaBuffer, Fence, Mmio, Segment};

/// Colored compression index. Reuse is possible after two complete wraps.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ticket(pub u16);
/// FIFO cursors including the wrap bit. Restore with the original buffers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Cursor {
    /// Next completion.
    pub head: u16,
    /// Next submission.
    pub tail: u16,
}
/// One result, pinning its storage against reuse until the borrow ends.
pub struct Completion<'a, D> {
    /// Original submission ticket.
    pub ticket: Ticket,
    /// The payload and fallback action.
    pub outcome: Outcome,
    buffer: &'a D,
    pos: usize,
    len: usize,
}
impl<D: DmaBuffer> Completion<'_, D> {
    /// Read only the bytes this descriptor owns. Abort, zero and error
    /// completions never expose an earlier page.
    pub fn copy(&self, out: &mut [u8]) -> Result<usize> {
        let target = out
            .get_mut(..self.len)
            .ok_or(Error::Invalid(Invalid::Length))?;
        if !target.is_empty() {
            self.buffer.read_bytes(self.pos, target);
        }
        Ok(self.len)
    }
}
pub(crate) fn valid(d: &impl DmaBuffer, n: usize, align: u64) -> bool {
    d.len() >= n && d.bus_addr().is_aligned(align) && wire::address(d.bus_addr(), n as u64)
}
pub(crate) fn overlaps(a: Segment, b: Segment) -> bool {
    a.addr.0 < b.end() && b.addr.0 < a.end()
}
pub(crate) fn span(d: &impl DmaBuffer, len: usize) -> Segment {
    Segment::new(d.bus_addr(), len as u32)
}
/// Storage and cursors of one compression FIFO.
pub struct Queue<D> {
    ring: DescRing<D, ConstShift<6>>,
    outputs: D,
    layout: Layout,
    cursor: Cursor,
}
impl<D: DmaBuffer> Queue<D> {
    /// Create an empty FIFO over a 64-byte aligned ring and one page per slot.
    pub fn new(fifo: D, outputs: D, depth: u32, layout: Layout) -> Result<Self> {
        Self::from_parts(fifo, outputs, depth, layout, Cursor::default())
    }
    /// Restore a FIFO over the same mappings with a trusted handoff cursor.
    pub fn from_parts(
        fifo: D,
        outputs: D,
        depth: u32,
        layout: Layout,
        cursor: Cursor,
    ) -> Result<Self> {
        if wire::completed(depth, cursor.head, cursor.tail, cursor.head).is_none() {
            return Err(Error::Invalid(Invalid::Queue));
        }
        let bytes = depth as usize * DESCRIPTOR;
        let total = depth as usize * PAGE;
        if !valid(&fifo, bytes, DESCRIPTOR as u64)
            || !valid(&outputs, total, PAGE as u64)
            || overlaps(span(&fifo, bytes), span(&outputs, total))
        {
            return Err(Error::Invalid(Invalid::Buffer));
        }
        let mut ring = DescRing::new(fifo, depth, ConstShift::<6>, DESCRIPTOR as u64)
            .map_err(|_| Error::Invalid(Invalid::Queue))?;
        let head = u32::from(cursor.head) & (depth - 1);
        let tail = u32::from(cursor.tail) & (depth - 1);
        if !ring.restore(head, tail, tail) {
            return Err(Error::Invalid(Invalid::Queue));
        }
        Ok(Self {
            ring,
            outputs,
            layout,
            cursor,
        })
    }
    /// State needed to re-borrow a FIFO.
    pub const fn state(&self) -> Cursor {
        self.cursor
    }
    /// Recover both original buffers in constructor order.
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.outputs)
    }
    /// Available descriptors, accounting for the reserved gap.
    pub const fn free(&self) -> u32 {
        self.ring.free()
    }
    /// Submitted descriptors still awaiting retirement.
    pub const fn outstanding(&self) -> u32 {
        self.ring.len()
    }
    /// Ring and output extents in the device's address space.
    pub(crate) fn regions(&self) -> [Segment; 2] {
        [
            span(self.ring.buffer(), self.ring.len_bytes()),
            span(&self.outputs, self.ring.size() as usize * PAGE),
        ]
    }
    pub(crate) fn location(&self) -> u64 {
        self.ring.bus_addr().0 | u64::from(self.ring.size().trailing_zeros())
    }
    pub(crate) fn reset(&mut self) {
        self.ring.reset();
        self.cursor = Cursor::default();
    }
    fn next(&self, n: u16) -> u16 {
        n.wrapping_add(1) & (2 * self.ring.size() - 1) as u16
    }
    pub(crate) fn submit(
        &mut self,
        m: &impl Mmio,
        h: &(impl Barrier + ?Sized),
        page: Segment,
    ) -> Result<Option<Ticket>> {
        if self.ring.is_full() {
            return Ok(None);
        }
        let pos = self.ring.tail().0 as usize * PAGE;
        let desc = self
            .layout
            .descriptor(page, self.outputs.bus_addr_at(pos))?;
        let word = status(m, CDESC_CTRL)?;
        if word & HALTED != 0 {
            return Err(Error::Device(Fault::Engine(word)));
        }
        self.outputs.sync_for_device(pos, PAGE);
        self.ring
            .push(&desc)
            .ok_or(Error::Invalid(Invalid::Queue))?;
        let ticket = Ticket(self.cursor.tail);
        let tail = self.next(ticket.0);
        self.cursor.tail = tail;
        self.ring
            .ring_doorbell_with(h, || m.write(CDESC_WRIDX, u64::from(tail)));
        Ok(Some(ticket))
    }
    pub(crate) fn ready(&self, m: &impl Mmio) -> Result<u32> {
        let ctrl = status(m, CDESC_CTRL)?;
        let device = ctrl as u16;
        let count = wire::completed(self.ring.size(), self.cursor.head, self.cursor.tail, device)
            .ok_or(Error::Device(Fault::Index(device)))?;
        if count == 0 && ctrl & HALTED != 0 {
            return Err(Error::Device(Fault::Engine(ctrl)));
        }
        Ok(count)
    }
    pub(crate) fn retire(&mut self, h: &(impl Barrier + ?Sized)) -> Result<Completion<'_, D>> {
        let slot = self.ring.head();
        let start = self.ring.offset(slot);
        h.fence(Fence::DmaRead);
        let d = self.ring.buffer();
        d.sync_for_cpu(start, DESCRIPTOR);
        let outcome = self
            .layout
            .decode(d.read_u64_le(start), d.read_u64_le(start + 8))?;
        let len = outcome.bytes();
        let pos = slot.0 as usize * PAGE + outcome.offset();
        if len != 0 {
            self.outputs.sync_for_cpu(pos, len);
        }
        let ticket = Ticket(self.cursor.head);
        self.ring.pop().ok_or(Error::Invalid(Invalid::Queue))?;
        self.cursor.head = self.next(ticket.0);
        Ok(Completion {
            ticket,
            outcome,
            buffer: &self.outputs,
            pos,
            len,
        })
    }
}
