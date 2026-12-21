//! Venus HFI shared memory layout. See `hfi_common.h` and
//! `__interface_queues_init`, `__write_queue` and `__read_queue` in
//! `hfi_common.c`. The 64-bit table cookie is deliberately zero.
//!
//! Queue headers contain fields owned concurrently by host and firmware.
//! Map the shared region coherent or uncached. The operations below
//! still issue explicit syncs and publication / observation fences.
use crate::{Fault, Invalid, Result, regs as r};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use vidc_hfi::{Command, Message, Region, ring::Ring};
use video::Arena;

/// Three firmware queues, each 1024 bytes × 50 buffers × 16 clients.
pub const QUEUE_BYTES: usize = 1024 * 50 * 16;
/// Queue capacity in words.
pub const WORDS: u32 = QUEUE_BYTES as u32 / 4;
/// Queue table header on the 64-bit OX interface.
pub const DIRECTORY: usize = 6 * 4 + 8 + 256;
/// Queue header size.
pub const HEADER: usize = 14 * 4;
/// Complete table with three entries.
pub const TABLE: usize = DIRECTORY + 3 * HEADER;
/// Size of each auxiliary page.
pub const PAGE: usize = 4096;
/// Uncached region admission size, rounded up to 1 MiB.
pub const SHARED: usize = (TABLE + 3 * QUEUE_BYTES + 2 * PAGE).next_multiple_of(1 << 20);
/// Optional debug map page.
pub const QDSS: usize = SHARED - 2 * PAGE;
/// System failure reason page.
pub const SFR: usize = SHARED - PAGE;
/// Required CPU scratch for a maximum-size incoming packet.
pub const SCRATCH_WORDS: usize = vidc_hfi::MESSAGE_BYTES as usize / 4;

/// Shared HFI queue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Queue {
    /// Host requests.
    Command,
    /// Firmware replies and asynchronous events.
    Message,
    /// Firmware log and coverage packets.
    Debug,
}
impl Queue {
    /// Header offset in bytes.
    pub const fn header(self) -> usize {
        DIRECTORY + self as usize * HEADER
    }
    /// Ring area offset in bytes.
    pub const fn data(self) -> usize {
        TABLE + self as usize * QUEUE_BYTES
    }
    /// Header request flags default. Debug intentionally never arms an interrupt.
    const fn arm(self) -> u32 {
        match self {
            Self::Debug => 0,
            _ => 1,
        }
    }
}
/// An optional, previously authorized and mapped QDSS trace region.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Trace {
    /// Firmware-visible contiguous page range.
    pub iova: Region,
    /// Physical base of the same mapping.
    pub physical: u32,
}
fn overlaps(a: Region, b: Region) -> bool {
    u64::from(a.addr) < u64::from(b.addr) + u64::from(b.len)
        && u64::from(b.addr) < u64::from(a.addr) + u64::from(a.len)
}

const RX: usize = 8 * 4;
const TX: usize = 9 * 4;
const READ: usize = 12 * 4;
const WRITE: usize = 13 * 4;

/// Caller-owned transport storage. Scratch is CPU-only and need not be
/// visible to firmware.
pub struct Buffers<'a, D> {
    /// Contiguous coherent or uncached DMA allocation. See [`SHARED`].
    pub shared: D,
    /// At least [`SCRATCH_WORDS`] host words for packet encoding and receipt.
    pub scratch: &'a mut [u32],
}
pub(crate) struct Transport<'a, D> {
    pub(crate) buffers: Buffers<'a, D>,
    pub(crate) arena: Arena,
    index: [u32; 3],
    peer: [u32; 3],
}
#[inline]
fn header(d: &impl DmaBuffer, q: Queue, field: usize) -> u32 {
    d.read_u32_le(q.header() + field)
}
#[inline]
fn publish(d: &mut impl DmaBuffer, q: Queue, field: usize, value: u32) {
    let pos = q.header() + field;
    d.write_u32_le(pos, value);
    d.sync_for_device(pos, 4);
}
#[inline]
fn observe<B: Barrier + ?Sized>(d: &impl DmaBuffer, b: &B, q: Queue, field: usize) -> u32 {
    let pos = q.header() + field;
    d.sync_for_cpu(pos, 4);
    let value = d.read_u32_le(pos);
    b.fence(Fence::DmaRead);
    value
}
#[inline]
fn copy_out(d: &mut impl DmaBuffer, offset: usize, src: &[u32]) {
    for (i, value) in src.iter().enumerate() {
        d.write_u32_le(offset + 4 * i, *value);
    }
    if !src.is_empty() {
        d.sync_for_device(offset, src.len() * 4);
    }
}
#[inline]
fn copy_in(d: &impl DmaBuffer, offset: usize, dst: &mut [u32]) {
    if !dst.is_empty() {
        d.sync_for_cpu(offset, dst.len() * 4);
    }
    for (i, value) in dst.iter_mut().enumerate() {
        *value = d.read_u32_le(offset + 4 * i);
    }
}
#[inline]
fn ring_doorbell<B: Barrier + ?Sized>(b: &B, regs: &impl Mmio) {
    // AR50 Lite __raise_interrupt_ar50_lt writes the literal shift value.
    b.fence(Fence::DmaWrite);
    regs.write(r::SOFT_INT, 1);
}

impl<'a, D: DmaBuffer> Transport<'a, D> {
    pub(crate) fn new(buffers: Buffers<'a, D>, trace: &[Trace]) -> Result<Self> {
        let arena = Arena::of(&buffers.shared).map_err(Invalid::Video)?;
        if arena.base() == 0
            || arena.bytes() < SHARED as u32
            || !arena.segment().addr.is_aligned(PAGE as u64)
        {
            return Err(Invalid::Mapping.into());
        }
        if buffers.scratch.len() < SCRATCH_WORDS || trace.len() > (PAGE - 8) / 16 {
            return Err(Invalid::Capacity.into());
        }
        for (i, entry) in trace.iter().enumerate() {
            let physical = Region {
                addr: entry.physical,
                len: entry.iova.len,
            };
            if !entry.iova.valid()
                || !physical.valid()
                || (entry.iova.addr | entry.iova.len | entry.physical) & 4095 != 0
            {
                return Err(Invalid::Mapping.into());
            }
            let dma = Region {
                addr: arena.base(),
                len: arena.bytes(),
            };
            if overlaps(entry.iova, dma)
                || trace[..i]
                    .iter()
                    .any(|other| overlaps(entry.iova, other.iova))
            {
                return Err(Invalid::Overlap.into());
            }
        }
        Ok(Self {
            buffers,
            arena,
            index: [0; 3],
            peer: [0; 3],
        })
    }
    pub(crate) fn initialize<B: Barrier + ?Sized>(&mut self, b: &B, trace: &[Trace]) {
        let d = &mut self.buffers.shared;
        let base = self.arena.base();
        self.index.fill(0);
        self.peer.fill(0);
        d.zero(0, TABLE);
        // Six words, an unused host pointer and a short, NUL-padded name.
        for (i, v) in [0, TABLE as u32, DIRECTORY as u32, HEADER as u32, 3, 3]
            .into_iter()
            .enumerate()
        {
            d.write_u32_le(4 * i, v);
        }
        d.write_bytes(32, b"msm_v4l2_vidc");
        for q in [Queue::Command, Queue::Message, Queue::Debug] {
            let values = [
                1,
                base + q.data() as u32,
                0x0101_0000 | q as u32,
                WORDS,
                0,
                0,
                1,
                1,
                q.arm(),
                0,
                0,
                0,
                0,
                0,
            ];
            for (i, v) in values.into_iter().enumerate() {
                d.write_u32_le(q.header() + 4 * i, v);
            }
        }
        d.sync_for_device(0, TABLE);
        d.zero(SFR, PAGE);
        d.write_u32_le(SFR, PAGE as u32);
        d.sync_for_device(SFR, PAGE);
        if !trace.is_empty() {
            d.write_u32_le(QDSS, trace.len() as u32);
            d.write_u32_le(QDSS + 4, base + QDSS as u32 + 8);
            for (i, entry) in trace.iter().enumerate() {
                for (k, v) in [entry.iova.addr, entry.physical, entry.iova.len, 0]
                    .into_iter()
                    .enumerate()
                {
                    d.write_u32_le(QDSS + 8 + 16 * i + 4 * k, v);
                }
            }
            d.sync_for_device(QDSS, 8 + 16 * trace.len());
        }
        b.fence(Fence::DmaWrite);
    }
    pub(crate) fn failure<B: Barrier + ?Sized>(&self, b: &B, dst: &mut [u8]) -> Result<usize> {
        let d = &self.buffers.shared;
        b.fence(Fence::DmaRead);
        d.sync_for_cpu(SFR, PAGE);
        let len = d.read_u32_le(SFR) as usize;
        if !(4..=PAGE).contains(&len) {
            return Err(Fault::Ring.into());
        }
        let n = dst.len().min(len - 4);
        d.read_bytes(SFR + 4, &mut dst[..n]);
        Ok(dst[..n].iter().position(|v| *v == 0).unwrap_or(n))
    }
    fn snapshot<B: Barrier + ?Sized>(&mut self, b: &B, q: Queue) -> Result<(u32, u32)> {
        let d = &self.buffers.shared;
        d.sync_for_cpu(q.header(), HEADER);
        let read = header(d, q, READ);
        let write = header(d, q, WRITE);
        b.fence(Fence::DmaRead);
        if header(d, q, 0) != 1
            || header(d, q, 4) != self.arena.base() + q.data() as u32
            || header(d, q, 8) != (0x0101_0000 | q as u32)
            || header(d, q, 12) != WORDS
            || header(d, q, 16) != 0
            || header(d, q, RX) > 1
            || header(d, q, TX) > 1
            || self.index[q as usize] != if q == Queue::Command { write } else { read }
        {
            return Err(Fault::Ring.into());
        }
        let seen = self.peer[q as usize];
        let moved = if q == Queue::Command {
            advanced(seen, read, write)?
        } else {
            let before = Ring::new(WORDS, read, seen).map_err(|_| Fault::Ring)?;
            if Ring::new(WORDS, seen, write)
                .map_err(|_| Fault::Ring)?
                .used()
                > before.free()
            {
                return Err(Fault::Ring.into());
            }
            write
        };
        self.peer[q as usize] = moved;
        Ok((read, write))
    }
    pub(crate) fn batch<'b, B: Barrier + ?Sized>(
        &'b mut self,
        b: &'b B,
    ) -> Result<Batch<'b, D, B>> {
        let (read, next) = self.snapshot(b, Queue::Command)?;
        Ok(Batch {
            shared: &mut self.buffers.shared,
            scratch: self.buffers.scratch,
            shadow: &mut self.index[0],
            peer: &mut self.peer[0],
            b,
            read,
            next,
        })
    }
    pub(crate) fn receive<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        q: Queue,
    ) -> Result<Option<Message<'_>>> {
        let (read, write) = self.snapshot(b, q)?;
        let d = &mut self.buffers.shared;
        let write = if read == write && q == Queue::Message {
            // Request before rechecking, closing the lost-wakeup window.
            publish(d, q, RX, 1);
            b.fence(Fence::Full);
            observe(d, b, q, WRITE)
        } else {
            write
        };
        let ring = Ring::new(WORDS, read, write).map_err(|_| Fault::Ring)?;
        self.peer[q as usize] = write;
        if ring.front().is_none() {
            return Ok(None);
        }
        let pos = q.data() + 4 * read as usize;
        d.sync_for_cpu(pos, 4);
        let bytes = d.read_u32_le(pos);
        let t = ring.pop(bytes).map_err(Fault::Packet)?;
        let packet = &mut self.buffers.scratch[..bytes as usize / 4];
        let (first, second) = packet.split_at_mut(t.first as usize);
        copy_in(d, pos, first);
        copy_in(d, q.data(), second);
        let message = Message::parse(packet).map_err(Fault::Packet)?;
        // Finish copying before allowing firmware to reuse any storage.
        publish(d, q, RX, if t.next == write { q.arm() } else { 0 });
        b.fence(Fence::Full);
        self.index[q as usize] = t.next;
        publish(d, q, READ, t.next);
        b.fence(Fence::Full);
        if observe(d, b, q, TX) == 1 {
            ring_doorbell(b, regs);
        }
        Ok(Some(message))
    }
}

// A firmware consumer may advance only over previously committed words.
pub(crate) fn advanced(previous: u32, current: u32, committed: u32) -> Result<u32> {
    let amount = Ring::new(WORDS, previous, current)
        .map_err(|_| Fault::Ring)?
        .used();
    let limit = Ring::new(WORDS, previous, committed)
        .map_err(|_| Fault::Ring)?
        .used();
    if amount > limit {
        return Err(Fault::Ring.into());
    }
    Ok(current)
}

/// A partial batch writes only uncommitted space. The write position
/// moves once, after all packets and all associated buffers are visible.
pub(crate) struct Batch<'a, D, B: ?Sized> {
    shared: &'a mut D,
    scratch: &'a mut [u32],
    shadow: &'a mut u32,
    peer: &'a mut u32,
    b: &'a B,
    read: u32,
    next: u32,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Batch<'_, D, B> {
    #[inline]
    pub(crate) fn emit(&mut self, cmd: Command<'_>) -> Result<()> {
        let q = Queue::Command;
        let packet = cmd.write(self.scratch).map_err(Invalid::Command)?;
        let words = packet.words();
        let bytes = words[0];
        let ring = Ring::new(WORDS, self.read, self.next).map_err(|_| Fault::Ring)?;
        let t = if let Ok(t) = ring.push(bytes) {
            t
        } else {
            publish(self.shared, q, TX, 1);
            self.b.fence(Fence::Full);
            self.read = advanced(
                self.read,
                observe(self.shared, self.b, q, READ),
                *self.shadow,
            )?;
            *self.peer = self.read;
            let ring = Ring::new(WORDS, self.read, self.next).map_err(|_| Fault::Ring)?;
            ring.push(bytes).map_err(|_| Invalid::Full)?
        };
        let (first, second) = words.split_at(t.first as usize);
        copy_out(self.shared, q.data() + 4 * t.index as usize, first);
        copy_out(self.shared, q.data(), second);
        self.next = t.next;
        Ok(())
    }
    #[inline]
    pub(crate) fn commit(self, regs: &impl Mmio) {
        let q = Queue::Command;
        if self.next == *self.shadow {
            return;
        }
        publish(self.shared, q, TX, 0);
        self.b.fence(Fence::DmaWrite);
        *self.shadow = self.next;
        publish(self.shared, q, WRITE, self.next);
        self.b.fence(Fence::Full);
        if observe(self.shared, self.b, q, RX) == 1 {
            ring_doorbell(self.b, regs);
        }
    }
}
