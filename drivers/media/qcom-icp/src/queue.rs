//! Shared memory: secondary heap, queue table, three rings and the failure
//! reason. Linux `cam_icp_allocate_shared_mem()`, `cam_hfi_init()`,
//! `hfi_write_cmd()` and `hfi_read_message()`.
//!
//! The fields of a queue header lie 64 bytes apart so that host and
//! firmware never share a cache line. Map the memory uncached or coherent.
//! The operations below still synchronize and fence.
use crate::{Error, Fault, Invalid, Result};
use hw::{Barrier, DmaBuffer, Fence};

/// Page of the firmware's memory map.
pub const PAGE: usize = 4096;
/// Secondary heap, private to the firmware, with its guard page.
pub const HEAP: usize = 0x10_0000 + PAGE;
/// Queue table.
pub const TABLE: usize = HEAP;
/// Command ring.
const COMMANDS: usize = TABLE + 2 * PAGE;
/// Message ring.
const MESSAGES: usize = COMMANDS + 0x2000 + PAGE;
/// Log ring.
const LOGS: usize = MESSAGES + 0x2000 + PAGE;
/// Failure reason: a size word and text.
pub const REASON: usize = LOGS + 0x1_9000 + PAGE;
/// Capacity of the failure reason text.
pub const REASON_BYTES: usize = 4096;
/// Bytes of the shared memory.
pub const SIZE: usize = REASON + 2 * PAGE;

const HEADERS: usize = 6 * 4;
/// `sizeof(struct hfi_q_hdr)`.
const HEADER: usize = (14 * 16 + 15) * 4;
/// Bytes of the queue table.
pub const TABLE_BYTES: usize = HEADERS + 3 * HEADER;
const READ: usize = 12;
const WRITE: usize = 13;

/// One of the three rings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Queue {
    /// Host to firmware.
    Command,
    /// Firmware to host.
    Message,
    /// Firmware log.
    Log,
}
impl Queue {
    /// Offset of the ring in the shared memory.
    #[must_use]
    pub const fn data(self) -> usize {
        match self {
            Self::Command => COMMANDS,
            Self::Message => MESSAGES,
            Self::Log => LOGS,
        }
    }
    /// Capacity in words.
    #[must_use]
    pub const fn words(self) -> u32 {
        match self {
            Self::Command | Self::Message => 2048,
            Self::Log => 25600,
        }
    }
    /// Offset of a header field, counted in table order.
    #[must_use]
    pub const fn field(self, index: usize) -> usize {
        TABLE + HEADERS + self as usize * HEADER + (15 + 16 * index) * 4
    }
    /// Offset of the read index.
    #[must_use]
    pub const fn read_index(self) -> usize {
        self.field(READ)
    }
    /// Offset of the write index.
    #[must_use]
    pub const fn write_index(self) -> usize {
        self.field(WRITE)
    }
}

/// Words waiting between two valid indexes.
#[must_use]
pub const fn used(read: u32, write: u32, size: u32) -> u32 {
    if write >= read {
        write - read
    } else {
        size - (read - write)
    }
}
/// Index after `by` words, `by` no larger than the ring.
#[must_use]
pub const fn advance(index: u32, by: u32, size: u32) -> u32 {
    let next = index + by;
    if next < size { next } else { next - size }
}

/// Shared memory with the indexes that the host owns.
pub(crate) struct Shared<D> {
    pub(crate) mem: D,
    base: u32,
    command: u32,
    read: [u32; 2],
}
impl<D: DmaBuffer> Shared<D> {
    pub(crate) fn new(mem: D) -> Result<Self> {
        let base = mem.bus_addr().0;
        if base == 0
            || !base.is_multiple_of(PAGE as u64)
            || mem.len() < SIZE
            || base + mem.len() as u64 > 1 << 32
        {
            return Err(Invalid::Shared.into());
        }
        Ok(Self {
            mem,
            base: base as u32,
            command: 0,
            read: [0; 2],
        })
    }
    pub(crate) const fn address(&self, offset: usize) -> u32 {
        self.base + offset as u32
    }
    /// Write the table and empty the rings. The firmware must not run.
    pub(crate) fn format<B: Barrier + ?Sized>(&mut self, b: &B) {
        self.command = 0;
        self.read = [0; 2];
        let base = self.base;
        let mem = &mut self.mem;
        mem.zero(TABLE, TABLE_BYTES);
        let table = [
            u32::MAX,
            TABLE_BYTES as u32,
            HEADERS as u32,
            HEADER as u32,
            3,
            3,
        ];
        for (i, v) in table.into_iter().enumerate() {
            mem.write_u32_le(TABLE + 4 * i, v);
        }
        for q in [Queue::Command, Queue::Message, Queue::Log] {
            // INTR_MODE: the log never raises an interrupt.
            let (watermark, armed) = match q {
                Queue::Log => (1024, 0),
                _ => (1, 1),
            };
            let fields = [
                1,
                base + q.data() as u32,
                q as u32,
                q.words(),
                0,
                0,
                1,
                watermark,
                armed,
            ];
            for (i, v) in fields.into_iter().enumerate() {
                mem.write_u32_le(q.field(i), v);
            }
        }
        mem.zero(REASON, 4 + REASON_BYTES);
        mem.write_u32_le(REASON, REASON_BYTES as u32);
        mem.sync_for_device(TABLE, TABLE_BYTES);
        mem.sync_for_device(REASON, 4 + REASON_BYTES);
        b.fence(Fence::DmaWrite);
    }
    /// An index that the firmware owns, checked.
    #[inline]
    fn peer<B: Barrier + ?Sized>(&self, b: &B, q: Queue, offset: usize) -> Result<u32> {
        self.mem.sync_for_cpu(offset, 4);
        let index = self.mem.read_u32_le(offset);
        b.fence(Fence::DmaRead);
        if index >= q.words() {
            return Err(Fault::Index(index).into());
        }
        Ok(index)
    }
    #[inline]
    fn publish(&mut self, offset: usize, index: u32) {
        self.mem.write_u32_le(offset, index);
        self.mem.sync_for_device(offset, 4);
    }
    /// Append a command. Ring the doorbell after it.
    #[inline]
    pub(crate) fn push<B: Barrier + ?Sized>(&mut self, b: &B, packet: &[u32]) -> Result<()> {
        let q = Queue::Command;
        let size = q.words();
        let read = self.peer(b, q, q.read_index())?;
        // One free word tells a full ring from an empty one.
        if size - used(read, self.command, size) <= packet.len() as u32 {
            return Err(Invalid::Full.into());
        }
        for word in packet {
            let at = q.data() + 4 * self.command as usize;
            self.mem.write_u32_le(at, *word);
            self.mem.sync_for_device(at, 4);
            self.command = advance(self.command, 1, size);
        }
        b.fence(Fence::DmaWrite);
        self.publish(q.write_index(), self.command);
        b.fence(Fence::DmaWrite);
        Ok(())
    }
    /// Take one packet. Copies its first words into `head`, its bytes from
    /// `body.0` on into `body.1`, and returns its size in words.
    #[inline]
    pub(crate) fn pop<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        q: Queue,
        head: &mut [u32],
        body: (usize, &mut [u8]),
    ) -> Result<Option<usize>> {
        let slot = usize::from(q == Queue::Log);
        let size = q.words();
        let read = self.read[slot];
        let write = self.peer(b, q, q.write_index())?;
        let ready = used(read, write, size);
        if ready == 0 {
            return Ok(None);
        }
        let mem = &self.mem;
        let word = |n: usize| {
            let at = q.data() + 4 * advance(read, n as u32, size) as usize;
            mem.sync_for_cpu(at, 4);
            mem.read_u32_le(at)
        };
        let bytes = word(0);
        let words = bytes / 4;
        if words < 2 || !bytes.is_multiple_of(4) || words > ready {
            let kind = if ready > 1 { word(1) } else { 0 };
            return Err(Fault::Message(kind).into());
        }
        let words = words as usize;
        for (i, w) in head.iter_mut().enumerate().take(words) {
            *w = word(i);
        }
        let (skip, body) = body;
        for (i, chunk) in body.chunks_mut(4).enumerate() {
            if skip + i < words {
                let bytes = word(skip + i).to_le_bytes();
                chunk.copy_from_slice(&bytes[..chunk.len()]);
            }
        }
        let next = advance(read, words as u32, size);
        self.read[slot] = next;
        self.publish(q.read_index(), next);
        Ok(Some(words))
    }
    /// Copy the failure text up to its terminator.
    pub(crate) fn reason(&self, text: &mut [u8]) -> usize {
        let len = text.len().min(REASON_BYTES);
        let text = &mut text[..len];
        if len != 0 {
            self.mem.sync_for_cpu(REASON + 4, len);
            self.mem.read_bytes(REASON + 4, text);
        }
        text.iter().position(|c| *c == 0).unwrap_or(len)
    }
    pub(crate) fn into_inner(self) -> D {
        self.mem
    }
}
/// Only the host changes its own indexes, so a corrupt ring stays corrupt
/// until the firmware restarts.
pub(crate) const fn is_corrupt(e: &Error) -> bool {
    matches!(e, Error::Device(Fault::Index(_) | Fault::Message(_)))
}
