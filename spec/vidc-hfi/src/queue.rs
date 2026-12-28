//! The three queues in memory shared with the firmware.
//!
//! The table, the queue headers and the order of index updates are the same
//! for the video codec and the computer vision engine. Both sides write the
//! headers. Map the region coherent or uncached. The code still issues the
//! syncs and fences of a streaming mapping.
//!
//! The module touches no register. It tells the driver when the firmware
//! wants its doorbell.
//!
//! linux: `venus_hfi_queue.c` in the video driver, `__write_queue`,
//! `__read_queue` and `__hfi_queue_init` in `cvp_hfi.c` of the EVA driver.
use crate::{Error, Result, ring::Ring};
use hw::{Barrier, DmaBuffer, Fence};

/// Bytes per queue, `VIDC_IFACEQ_QUEUE_SIZE` and `CVP_IFACEQ_QUEUE_SIZE`.
pub const QUEUE_BYTES: usize = 1024 * 50 * 16;
/// Words per queue.
pub const WORDS: u32 = QUEUE_BYTES as u32 / 4;
/// Table header with a host pointer and a name.
pub const DIRECTORY: usize = 6 * 4 + 8 + 256;
/// One queue header.
pub const HEADER: usize = 14 * 4;
/// Table header and all queue headers.
pub const TABLE: usize = DIRECTORY + 3 * HEADER;
/// Table and queues.
pub const BYTES: usize = TABLE + 3 * QUEUE_BYTES;

const RX: usize = 8 * 4;
const TX: usize = 9 * 4;
const READ: usize = 12 * 4;
const WRITE: usize = 13 * 4;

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

/// A message copied out of a queue.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fetched {
    /// Words copied. The first one holds the checked length in bytes.
    pub words: usize,
    /// The firmware waits for the space. Ring its doorbell.
    pub doorbell: bool,
}

/// Host side of the queues at the start of one shared region.
pub struct Exchange<D> {
    memory: D,
    base: u32,
    // Own index and last checked index of the firmware, per queue.
    index: [u32; 3],
    peer: [u32; 3],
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

impl<D: DmaBuffer> Exchange<D> {
    /// Use a region whose first [`BYTES`] bytes the device sees at `base`.
    /// The caller has checked the 32-bit range.
    pub fn new(memory: D, base: u32) -> Result<Self> {
        if memory.len() < BYTES {
            return Err(Error::Space);
        }
        Ok(Self {
            memory,
            base,
            index: [0; 3],
            peer: [0; 3],
        })
    }
    /// The whole region.
    pub const fn memory(&self) -> &D {
        &self.memory
    }
    /// The whole region. Leave the first [`BYTES`] bytes alone.
    pub const fn memory_mut(&mut self) -> &mut D {
        &mut self.memory
    }
    /// Give the region back.
    pub fn into_memory(self) -> D {
        self.memory
    }
    /// Device address of the region.
    pub const fn base(&self) -> u32 {
        self.base
    }
    /// Write empty queues while the firmware is off. Fence before the start.
    pub fn initialize(&mut self, name: &[u8]) {
        let base = self.base;
        let d = &mut self.memory;
        self.index = [0; 3];
        self.peer = [0; 3];
        d.zero(0, TABLE);
        for (i, value) in [0, TABLE, DIRECTORY, HEADER, 3, 3].into_iter().enumerate() {
            d.write_u32_le(4 * i, value as u32);
        }
        d.write_bytes(32, &name[..name.len().min(255)]);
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
    }
    fn snapshot<B: Barrier + ?Sized>(&mut self, b: &B, q: Queue) -> Result<(u32, u32)> {
        let d = &self.memory;
        d.sync_for_cpu(q.header(), HEADER);
        let header = |field| d.read_u32_le(q.header() + field);
        let read = header(READ);
        let write = header(WRITE);
        b.fence(Fence::DmaRead);
        if header(0) != 1
            || header(4) != self.base + q.data() as u32
            || header(8) != (0x0101_0000 | q as u32)
            || header(12) != WORDS
            || header(RX) > 1
            || header(TX) > 1
            || self.index[q as usize] != if q == Queue::Command { write } else { read }
        {
            return Err(Error::Ring);
        }
        let seen = self.peer[q as usize];
        self.peer[q as usize] = if q == Queue::Command {
            advanced(seen, read, write)?
        } else {
            let before = Ring::new(WORDS, read, seen)?;
            let added = Ring::new(WORDS, seen, write)?;
            if added.used() > before.free() {
                return Err(Error::Ring);
            }
            write
        };
        Ok((read, write))
    }
    /// Collect commands that are published together.
    pub fn batch<'a, B: Barrier + ?Sized>(&'a mut self, b: &'a B) -> Result<Batch<'a, D, B>> {
        let (read, next) = self.snapshot(b, Queue::Command)?;
        Ok(Batch {
            memory: &mut self.memory,
            shadow: &mut self.index[0],
            peer: &mut self.peer[0],
            b,
            read,
            next,
        })
    }
    /// Copy the next entry of a firmware queue. A longer one than `dst` is a
    /// length error, and the queue stays as it is.
    pub fn fetch<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        q: Queue,
        dst: &mut [u32],
    ) -> Result<Option<Fetched>> {
        let (read, write) = self.snapshot(b, q)?;
        let d = &mut self.memory;
        let write = if read == write && q == Queue::Message {
            // Request before the second look, which closes the window for a
            // lost wakeup.
            publish(d, q, RX, 1);
            b.fence(Fence::Full);
            observe(d, b, q, WRITE)
        } else {
            write
        };
        let ring = Ring::new(WORDS, read, write)?;
        self.peer[q as usize] = write;
        if ring.front().is_none() {
            return Ok(None);
        }
        let pos = q.data() + 4 * read as usize;
        d.sync_for_cpu(pos, 4);
        let bytes = d.read_u32_le(pos);
        let t = ring.pop(bytes)?;
        let words = bytes as usize / 4;
        let packet = dst.get_mut(..words).ok_or(Error::Length)?;
        let (first, second) = packet.split_at_mut(t.first as usize);
        copy_in(d, pos, first);
        copy_in(d, q.data(), second);
        // The firmware may have changed the length since the check.
        packet[0] = bytes;
        // The copy is complete before the firmware may reuse the space.
        publish(d, q, RX, if t.next == write { q.arm() } else { 0 });
        b.fence(Fence::Full);
        self.index[q as usize] = t.next;
        publish(d, q, READ, t.next);
        b.fence(Fence::Full);
        Ok(Some(Fetched {
            words,
            doorbell: observe(d, b, q, TX) == 1,
        }))
    }
}

/// Check a consumer index of the firmware. It may consume only what was
/// committed.
pub fn advanced(previous: u32, current: u32, committed: u32) -> Result<u32> {
    let amount = Ring::new(WORDS, previous, current)?.used();
    let limit = Ring::new(WORDS, previous, committed)?.used();
    if amount > limit {
        return Err(Error::Ring);
    }
    Ok(current)
}

/// Commands written into free space and published together, so a batch that
/// does not fit leaves no trace.
pub struct Batch<'a, D, B: ?Sized> {
    memory: &'a mut D,
    shadow: &'a mut u32,
    peer: &'a mut u32,
    b: &'a B,
    read: u32,
    next: u32,
}
impl<D: DmaBuffer, B: Barrier + ?Sized> Batch<'_, D, B> {
    /// Add one entry. Its first word is its length in bytes. A full queue is
    /// a space error, and the firmware then reports progress.
    #[inline]
    pub fn push(&mut self, words: &[u32]) -> Result<()> {
        let bytes = *words.first().ok_or(Error::Length)?;
        if bytes as usize != words.len() * 4 {
            return Err(Error::Length);
        }
        let t = match Ring::new(WORDS, self.read, self.next)?.push(bytes) {
            Err(Error::Space) => {
                let q = Queue::Command;
                publish(self.memory, q, TX, 1);
                self.b.fence(Fence::Full);
                self.read = advanced(
                    self.read,
                    observe(self.memory, self.b, q, READ),
                    *self.shadow,
                )?;
                *self.peer = self.read;
                Ring::new(WORDS, self.read, self.next)?.push(bytes)?
            }
            other => other?,
        };
        let (first, second) = words.split_at(t.first as usize);
        let data = Queue::Command.data();
        copy_out(self.memory, data + 4 * t.index as usize, first);
        copy_out(self.memory, data, second);
        self.next = t.next;
        Ok(())
    }
    /// Publish. The value tells that the firmware waits for the doorbell.
    #[inline]
    #[must_use]
    pub fn commit(self) -> bool {
        let q = Queue::Command;
        if self.next == *self.shadow {
            return false;
        }
        publish(self.memory, q, TX, 0);
        self.b.fence(Fence::DmaWrite);
        *self.shadow = self.next;
        publish(self.memory, q, WRITE, self.next);
        self.b.fence(Fence::Full);
        observe(self.memory, self.b, q, RX) == 1
    }
}

/// Copy the text of a log line up to its end and return its full length.
/// Two generations put a different header in front of it.
pub fn text(words: &[u32], dst: &mut [u8]) -> usize {
    let mut total = 0;
    for byte in words
        .iter()
        .flat_map(|w| w.to_le_bytes())
        .take_while(|b| *b != 0)
    {
        if let Some(slot) = dst.get_mut(total) {
            *slot = byte;
        }
        total += 1;
    }
    total
}
