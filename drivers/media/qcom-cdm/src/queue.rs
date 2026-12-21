//! Command DMA ownership and inline completion tags. Linux
//! `cam_hw_cdm_submit_bl`, `cam_hw_cdm_submit_gen_irq` and
//! `cam_hw_cdm_commit_bl_write`. A request and its generated IRQ
//! occupy the same FIFO entry, so the two cannot be separated.
use crate::{
    Config, Controller, Fault, Fifo, Invalid, List, Result, Unsupported, ctrl::read, regs as r,
};
use cdm::{Command, Decoder, Interrupt, Span};
use hw::{Barrier, DmaBuffer, Fence, Mmio, Ring};

/// Immutable command or LUT payload. The client holds this mapping through
/// completion of all tickets referring to it.
pub struct Upload<D> {
    buffer: D,
    span: Span,
    program: bool,
}
impl<D: DmaBuffer> Upload<D> {
    fn new(buffer: D, n: usize, program: bool) -> Result<Self> {
        if n > buffer.len() {
            return Err(Invalid::Buffer.into());
        }
        let span = Span::new(buffer.bus_addr().0, n).map_err(|_| Invalid::Buffer)?;
        Ok(Self {
            buffer,
            span,
            program,
        })
    }
    /// Validate and prepare an indirect list without further references or
    /// client-generated IRQs.
    pub fn program(buffer: D, words: &[u32]) -> Result<Self> {
        let n = words.len().checked_mul(4).ok_or(Invalid::Buffer)?;
        let mut upload = Self::new(buffer, n, true)?;
        check_words(words, |_, _| Err(Unsupported::Nested.into()))?;
        write_words(&mut upload.buffer, 0, words);
        Ok(upload)
    }
    /// Store a dword-aligned DMI table in hardware byte order.
    pub fn table(buffer: D, data: &[u8]) -> Result<Self> {
        let mut upload = Self::new(buffer, data.len(), false)?;
        upload.buffer.write_bytes(0, data);
        Ok(upload)
    }
    /// Use this address and exact length in the referencing command.
    #[must_use]
    pub const fn span(&self) -> Span {
        self.span
    }
    /// Recover the buffer once all referencing tickets have retired or
    /// their queues have completed a reset.
    pub fn into_buffers(self) -> D {
        self.buffer
    }
}

#[inline]
fn write_words<D: DmaBuffer>(d: &mut D, at: usize, words: &[u32]) {
    for (i, &v) in words.iter().enumerate() {
        d.write_u32_le(at + 4 * i, v);
    }
}
#[inline]
fn check_words(words: &[u32], mut reference: impl FnMut(Span, bool) -> Result<()>) -> Result<()> {
    if words.is_empty() {
        return Err(Invalid::Command.into());
    }
    for cmd in Decoder::new(words) {
        match cmd.map_err(|_| Invalid::Command)? {
            Command::Irq(_) => return Err(Unsupported::Inline.into()),
            Command::Indirect(span) => reference(span, true)?,
            Command::Dmi { source, .. } => reference(source, false)?,
            _ => (),
        }
    }
    Ok(())
}
fn overlaps(span: Span, addr: u64, len: usize) -> bool {
    let start = u64::from(span.addr());
    start < addr + len as u64 && addr < start + span.bytes() as u64
}

/// One submitted command list. A ticket is local to its issuing controller
/// and remains meaningful only until a reset or stop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ticket {
    fifo: Fifo,
    tag: u8,
    generation: u64,
    serial: u64,
    arena: u32,
}
impl Ticket {
    /// Dispatch context.
    #[must_use]
    pub const fn fifo(self) -> Fifo {
        self.fifo
    }
    /// On-wire completion tag, reused after wrap.
    #[must_use]
    pub const fn tag(self) -> u8 {
        self.tag
    }
    /// Monotonic sequence within this context and generation.
    #[must_use]
    pub const fn serial(self) -> u64 {
        self.serial
    }
}

#[derive(Debug, Clone, Copy)]
pub(crate) struct Queue {
    ring: Ring,
    offset: usize,
    issued: u64,
}
impl Queue {
    pub(crate) fn allocate(cfg: &Config) -> [Self; 4] {
        let mut offset = 0;
        cfg.depths.map(|depth| {
            let q = Self {
                ring: Ring::new(u32::from(depth.max(2))),
                offset,
                issued: 0,
            };
            offset += cfg.slot_bytes * usize::from(depth);
            q
        })
    }
    /// Hardware writes the most recent completed tag. The entire
    /// preceding prefix in the same FIFO has retired. Coalesced IRQ
    /// snapshots may repeat the most recently retired tag.
    #[inline]
    pub(crate) fn retire(&mut self, f: Fifo, tag: u8) -> Result<u16> {
        let done = u32::from(tag);
        let fault = Fault::Tag { fifo: f as u8, tag };
        if done >= self.ring.size() {
            return Err(fault.into());
        }
        let next = self.ring.next(done);
        let n = self.ring.distance(self.ring.head().0, next);
        if n > self.ring.len()
            || (n == 0 && self.issued == u64::from(self.ring.len()))
            || !self.ring.set_head(next)
        {
            return Err(fault.into());
        }
        Ok(n as u16)
    }
}

impl<M: Mmio, D: DmaBuffer> Controller<M, D> {
    /// Outstanding lists still owned by one context.
    #[must_use]
    #[inline]
    pub const fn outstanding(&self, f: Fifo) -> u16 {
        self.queues[f as usize].ring.len() as u16
    }
    /// No outstanding tickets on any context.
    #[must_use]
    #[inline]
    pub fn idle(&self) -> bool {
        self.queues.iter().all(|q| q.ring.is_empty())
    }
    /// Check a previously issued ticket against the retirement watermark.
    #[inline]
    pub fn completed(&self, t: Ticket) -> Result<bool> {
        self.ready()?;
        let q = &self.queues[t.fifo as usize];
        if t.generation != self.generation || t.arena != self.base || t.serial > q.issued {
            return Err(Invalid::Ticket.into());
        }
        Ok(t.serial <= q.issued - u64::from(q.ring.len()))
    }
    /// Number of free slots after reserving the last FIFO entry and
    /// accounting for both device pending requests and unretired tickets.
    #[inline]
    pub fn available(&self, f: Fifo) -> Result<u16> {
        self.ready()?;
        let depth = self.cfg.depths[f as usize];
        if depth == 0 {
            return Err(Invalid::Disabled(f as u8).into());
        }
        let pending = f.pending(read(&self.regs, f.pending_reg())?);
        if pending > depth {
            return Err(Fault::Pending(pending).into());
        }
        Ok((depth - 1).saturating_sub(self.outstanding(f).max(pending)))
    }
    /// Submit a complete, nonempty inline list. A final arbitration
    /// boundary lets the dispatcher choose another ready context.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, f: Fifo, words: &[u32]) -> Result<Ticket> {
        self.submit_with::<B, D>(b, f, words, &[], true)
    }
    /// Submit with validated external input mappings and a selected
    /// arbitration boundary. The caller must retain all uploads, arena
    /// and target resources until completion or a successful reset.
    #[inline]
    pub fn submit_with<B: Barrier + ?Sized, X: DmaBuffer>(
        &mut self,
        b: &B,
        f: Fifo,
        words: &[u32],
        uploads: &[&Upload<X>],
        arbitrate: bool,
    ) -> Result<Ticket> {
        self.ready()?;
        let bytes = words
            .len()
            .checked_mul(4)
            .and_then(|n| n.checked_add(8))
            .filter(|&n| n <= self.cfg.slot_bytes)
            .ok_or(Invalid::Slot)?;
        for (i, u) in uploads.iter().enumerate() {
            if overlaps(u.span, u64::from(self.base), self.bytes)
                || uploads[..i]
                    .iter()
                    .any(|v| overlaps(u.span, u64::from(v.span.addr()), v.span.bytes()))
            {
                return Err(Invalid::Reference.into());
            }
        }
        check_words(words, |span, program| {
            if uploads
                .iter()
                .any(|u| u.span == span && u.program == program)
            {
                Ok(())
            } else {
                Err(Invalid::Reference.into())
            }
        })?;
        if self.available(f)? == 0 {
            return Err(Invalid::Full(f as u8).into());
        }
        let q = &mut self.queues[f as usize];
        let serial = q.issued.checked_add(1).ok_or(Invalid::Exhausted)?;
        let slot = q.ring.tail();
        let at = q.offset + slot.offset(self.cfg.slot_bytes);
        let tag = slot.0 as u8;
        let list = List::new(u64::from(self.base) + at as u64, bytes, tag, arbitrate)?;
        let irq = Interrupt::Fifo {
            index: f as u8,
            tag,
        }
        .words()
        .map_err(|_| Invalid::Command)?;
        q.ring.push().ok_or(Invalid::Full(f as u8))?;
        q.issued = serial;
        write_words(&mut self.arena, at, words);
        write_words(&mut self.arena, at + bytes - 8, &irq);
        self.arena.sync_for_device(at, bytes);
        for u in uploads {
            u.buffer.sync_for_device(0, u.span.bytes());
        }
        b.fence(Fence::DmaWrite);
        self.regs.write(f.reg(r::BL_FIFO_BASE), list.base);
        self.regs.write(f.reg(r::BL_FIFO_LEN), list.word);
        self.regs.write(f.reg(r::BL_FIFO_STORE), 1);
        Ok(Ticket {
            fifo: f,
            tag,
            generation: self.generation,
            serial,
            arena: self.base,
        })
    }
}

#[cfg(kani)]
pub(crate) fn prove_retire(size: u32, head: u32, used: u32, tag: u8) {
    let mut ring = Ring::new(size);
    assert!(ring.set_head(head));
    assert!(ring.set_tail((head + used) % size));
    let mut q = Queue {
        ring,
        offset: 0,
        issued: u64::from(used),
    };
    let result = q.retire(Fifo::F0, tag);
    let distance = (size + u32::from(tag) - head) % size;
    let valid = u32::from(tag) < size && distance < used;
    assert_eq!(result.is_ok(), valid);
    if let Ok(n) = result {
        assert_eq!(u32::from(n), distance + 1);
        assert_eq!(q.ring.len(), used - distance - 1);
    } else {
        assert_eq!(q.ring.len(), used);
    }
}
