//! Shared memory between host and firmware: the queue table, three queues,
//! the register window table and the failure reason page.
//!
//! The headers are written by both sides. Map the region coherent or
//! uncached. The code still issues the syncs and fences of a streaming
//! mapping, so a cached mapping with maintenance works as well.
//!
//! linux: `venus_hfi_queue.c`.
use crate::{Fault, Invalid, Result, regs as r};
use hw::{Barrier, DmaBuffer, Fence, Mmio};
use vidc_hfi::{
    gen2::{MESSAGE_BYTES, Message, Request, Writer},
    ring::Ring,
};
use video::Arena;

/// Bytes per queue, `VIDC_IFACEQ_QUEUE_SIZE`.
pub const QUEUE_BYTES: usize = 1024 * 50 * 16;
/// Words per queue.
pub const WORDS: u32 = QUEUE_BYTES as u32 / 4;
/// Table header.
pub const DIRECTORY: usize = 6 * 4 + 8 + 256;
/// One queue header.
pub const HEADER: usize = 14 * 4;
/// Table header and all queue headers.
pub const TABLE: usize = DIRECTORY + 3 * HEADER;
/// Size of each auxiliary page.
pub const PAGE: usize = 4096;
/// Size of the shared region, `SHARED_QSIZE`.
pub const SHARED: usize = (TABLE + 3 * QUEUE_BYTES + 2 * PAGE).next_multiple_of(1 << 20);
/// Register window table.
pub const WINDOWS: usize = SHARED - 2 * PAGE;
/// Failure reason page.
pub const SFR: usize = SHARED - PAGE;
const MESSAGE_WORDS: usize = MESSAGE_BYTES as usize / 4;
/// Host words for one outgoing and one incoming message.
pub const SCRATCH_WORDS: usize = 2 * MESSAGE_WORDS;

/// One of the three queues.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Queue {
    /// Host requests.
    Command,
    /// Replies, completions and events.
    Message,
    /// Firmware log lines.
    Debug,
}
impl Queue {
    /// Offset of the header.
    pub const fn header(self) -> usize {
        DIRECTORY + self as usize * HEADER
    }
    /// Offset of the ring.
    pub const fn data(self) -> usize {
        TABLE + self as usize * QUEUE_BYTES
    }
    // Log lines never raise an interrupt.
    const fn arm(self) -> u32 {
        match self {
            Self::Debug => 0,
            _ => 1,
        }
    }
}

/// Register range the caller mapped into the firmware address space.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Window {
    /// Which registers.
    pub kind: WindowKind,
    /// Device address of the mapping.
    pub address: u32,
    /// Mapped bytes.
    pub bytes: u32,
}
/// Register ranges the firmware reads directly. The value is the word index
/// in the window table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum WindowKind {
    /// Always-on power registers.
    AlwaysOn = 11,
    /// Inter-processor fence registers.
    Fence = 19,
    /// Global timer.
    Timer = 21,
}

const RX: usize = 8 * 4;
const TX: usize = 9 * 4;
const READ: usize = 12 * 4;
const WRITE: usize = 13 * 4;

/// Memory of the transport.
pub struct Buffers<'a, D> {
    /// Region of [`SHARED`] bytes, page aligned.
    pub shared: D,
    /// At least [`SCRATCH_WORDS`] host words. The device never sees them.
    pub scratch: &'a mut [u32],
}
pub(crate) struct Transport<'a, D> {
    pub(crate) buffers: Buffers<'a, D>,
    pub(crate) arena: Arena,
    index: [u32; 3],
    peer: [u32; 3],
    // Numbers of the next message and packet.
    next: [u32; 2],
    // Words of the message held in the receive half of the scratch.
    held: usize,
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
    b.fence(Fence::DmaWrite);
    // linux: __raise_interrupt_iris4
    regs.write(r::SOFT_INT, 1);
}

impl<'a, D: DmaBuffer> Transport<'a, D> {
    pub(crate) fn new(buffers: Buffers<'a, D>, windows: &[Window]) -> Result<Self> {
        let arena = Arena::of(&buffers.shared).map_err(Invalid::Video)?;
        if arena.base() == 0
            || arena.bytes() < SHARED as u32
            || !arena.segment().addr.is_aligned(PAGE as u64)
            || buffers.scratch.len() < SCRATCH_WORDS
        {
            return Err(Invalid::Mapping.into());
        }
        if windows.iter().enumerate().any(|(i, w)| {
            w.address == 0 || w.bytes == 0 || windows[..i].iter().any(|v| v.kind == w.kind)
        }) {
            return Err(Invalid::Config.into());
        }
        Ok(Self {
            buffers,
            arena,
            index: [0; 3],
            peer: [0; 3],
            next: [0; 2],
            held: 0,
        })
    }
    /// linux: `venus_hfi_queue_init`.
    pub(crate) fn initialize<B: Barrier + ?Sized>(&mut self, b: &B, windows: &[Window]) {
        let base = self.arena.base();
        let d = &mut self.buffers.shared;
        self.index = [0; 3];
        self.peer = [0; 3];
        self.held = 0;
        d.zero(0, TABLE);
        for (i, value) in [0, TABLE, DIRECTORY, HEADER, 3, 3].into_iter().enumerate() {
            d.write_u32_le(4 * i, value as u32);
        }
        d.write_bytes(32, b"msm_v4l2_vidc");
        for q in [Queue::Command, Queue::Message, Queue::Debug] {
            let fields = [
                1,
                base + q.data() as u32,
                0x0101_0000 | q as u32,
                WORDS,
                0,
                0,
                1,
                1,
                q.arm(),
            ];
            for (i, value) in fields.into_iter().enumerate() {
                d.write_u32_le(q.header() + 4 * i, value);
            }
        }
        d.sync_for_device(0, TABLE);
        d.zero(WINDOWS, 2 * PAGE);
        // Version of the window table.
        d.write_u32_le(WINDOWS, 1);
        for w in windows {
            let at = WINDOWS + 4 * w.kind as usize;
            d.write_u32_le(at, w.address);
            d.write_u32_le(at + 4, w.bytes);
        }
        d.write_u32_le(SFR, PAGE as u32);
        d.sync_for_device(WINDOWS, 2 * PAGE);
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
            || header(d, q, RX) > 1
            || header(d, q, TX) > 1
            || self.index[q as usize] != if q == Queue::Command { write } else { read }
        {
            return Err(Fault::Ring.into());
        }
        let seen = self.peer[q as usize];
        self.peer[q as usize] = if q == Queue::Command {
            advanced(seen, read, write)?
        } else {
            let before = Ring::new(WORDS, read, seen).map_err(|_| Fault::Ring)?;
            let added = Ring::new(WORDS, seen, write).map_err(|_| Fault::Ring)?;
            if added.used() > before.free() {
                return Err(Fault::Ring.into());
            }
            write
        };
        Ok((read, write))
    }
    pub(crate) fn batch<'b, B: Barrier + ?Sized>(
        &'b mut self,
        b: &'b B,
    ) -> Result<Batch<'b, D, B>> {
        let (read, next) = self.snapshot(b, Queue::Command)?;
        Ok(Batch {
            shared: &mut self.buffers.shared,
            scratch: &mut self.buffers.scratch[..MESSAGE_WORDS],
            shadow: &mut self.index[0],
            peer: &mut self.peer[0],
            ids: &mut self.next,
            b,
            read,
            next,
        })
    }
    // Copy the next entry of a firmware queue into one half of the scratch.
    fn fetch<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        q: Queue,
        half: usize,
    ) -> Result<Option<(usize, u32)>> {
        let (read, write) = self.snapshot(b, q)?;
        let d = &mut self.buffers.shared;
        let write = if read == write && q == Queue::Message {
            // Request before the second look, which closes the window for a
            // lost wakeup.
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
        if bytes > MESSAGE_BYTES {
            return Err(Fault::Packet(vidc_hfi::Error::Length).into());
        }
        let t = ring.pop(bytes).map_err(Fault::Packet)?;
        let words = bytes as usize / 4;
        let packet = &mut self.buffers.scratch[half..half + words];
        let (first, second) = packet.split_at_mut(t.first as usize);
        copy_in(d, pos, first);
        copy_in(d, q.data(), second);
        // The copy is complete before the firmware may reuse the space.
        publish(d, q, RX, if t.next == write { q.arm() } else { 0 });
        b.fence(Fence::Full);
        self.index[q as usize] = t.next;
        publish(d, q, READ, t.next);
        b.fence(Fence::Full);
        if observe(d, b, q, TX) == 1 {
            ring_doorbell(b, regs);
        }
        Ok(Some((words, bytes)))
    }
    /// Hold the next message, replacing the one before.
    pub(crate) fn receive<B: Barrier + ?Sized>(&mut self, b: &B, regs: &impl Mmio) -> Result<bool> {
        self.held = 0;
        let Some((words, _)) = self.fetch(b, regs, Queue::Message, MESSAGE_WORDS)? else {
            return Ok(false);
        };
        self.held = words;
        self.message().map_err(Fault::Packet)?;
        Ok(true)
    }
    /// The message held since the last successful [`Self::receive`].
    pub(crate) fn message(&self) -> vidc_hfi::Result<Message<'_>> {
        Message::parse(&self.buffers.scratch[MESSAGE_WORDS..MESSAGE_WORDS + self.held])
    }
    /// Copy one log line and return its full length.
    /// linux: `__flush_debug_queue`.
    pub(crate) fn log<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        regs: &impl Mmio,
        dst: &mut [u8],
    ) -> Result<Option<usize>> {
        // Header with the size, a level and two reserved words.
        const LINE: usize = 4;
        let Some((words, _)) = self.fetch(b, regs, Queue::Debug, 0)? else {
            return Ok(None);
        };
        let text = self.buffers.scratch[..words].get(LINE..).unwrap_or(&[]);
        let bytes = text.iter().flat_map(|w| w.to_le_bytes());
        let mut total = 0;
        for byte in bytes.take_while(|b| *b != 0) {
            if let Some(slot) = dst.get_mut(total) {
                *slot = byte;
            }
            total += 1;
        }
        Ok(Some(total))
    }
}

// The firmware may consume only what was committed.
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

/// Messages written into free space and published together, so a batch that
/// does not fit leaves no trace.
pub(crate) struct Batch<'a, D, B: ?Sized> {
    shared: &'a mut D,
    scratch: &'a mut [u32],
    shadow: &'a mut u32,
    peer: &'a mut u32,
    ids: &'a mut [u32; 2],
    b: &'a B,
    read: u32,
    next: u32,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Batch<'_, D, B> {
    /// One message with one packet, as the vendor driver sends everything
    /// but the system initialization.
    #[inline]
    pub(crate) fn send(&mut self, session: u32, request: Request<'_>) -> Result<()> {
        self.message(session, &[request])
    }
    pub(crate) fn message(&mut self, session: u32, requests: &[Request<'_>]) -> Result<()> {
        let [id, packet] = *self.ids;
        let mut w = Writer::new(self.scratch, session, id, packet).map_err(Invalid::Command)?;
        for request in requests {
            w.push(*request).map_err(Invalid::Command)?;
        }
        let next = w.next();
        let words = w.words();
        let bytes = words[0];
        let ring = Ring::new(WORDS, self.read, self.next).map_err(|_| Fault::Ring)?;
        let t = if let Ok(t) = ring.push(bytes) {
            t
        } else {
            let q = Queue::Command;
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
        let data = Queue::Command.data();
        copy_out(self.shared, data + 4 * t.index as usize, first);
        copy_out(self.shared, data, second);
        self.next = t.next;
        *self.ids = [id.wrapping_add(1), next];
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
