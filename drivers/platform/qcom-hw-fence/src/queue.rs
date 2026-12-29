//! Queues of 64-byte messages. Indices count 32-bit words.
use crate::layout::{PAYLOAD, Queue};
use crate::{Fault, Invalid, Result, Shared};
use hw::{Barrier, Fence};

/// `tx_wm`, `read_index` and `write_index` in the queue header.
const WATERMARK: usize = 28;
const READ: usize = 64;
const WRITE: usize = 128;
/// Words in a message.
pub(crate) const WORDS: u32 = (PAYLOAD / 4) as u32;
/// The error code's word.
const ERROR: usize = 12;
/// The fence's handle.
const HANDLE: usize = 6;

pub(crate) type Message = [u32; WORDS as usize];

/// An index that points at a message.
pub(crate) const fn sane(index: u32, size: u32) -> bool {
    index < size && index.is_multiple_of(WORDS)
}

/// The index after one message.
pub(crate) const fn next(index: u32, size: u32) -> u32 {
    if index + WORDS >= size {
        0
    } else {
        index + WORDS
    }
}

/// Words that are free. A full queue would look empty, so one message's
/// worth always is.
pub(crate) const fn free(read: u32, write: u32, size: u32) -> u32 {
    if read <= write {
        size - (write - read)
    } else {
        read - write
    }
}

impl Queue {
    const fn size(&self) -> u32 {
        (self.bytes / 4) as u32
    }
    /// The word that says how far this side has written.
    const fn write_at(&self) -> usize {
        self.header + if self.watermark { WATERMARK } else { WRITE }
    }
    const fn message_at(&self, index: u32) -> usize {
        self.data + index as usize * 4
    }

    fn indices<D: Shared>(&self, m: &D) -> Result<(u32, u32)> {
        let read = m.read_u32_le(self.header + READ);
        let write = m.read_u32_le(self.write_at());
        for i in [read, write] {
            if !sane(i, self.size()) {
                return Err(Fault::Index(i).into());
            }
        }
        Ok((read, write))
    }

    /// linux: the loop in `init_hw_fences_queues()`
    pub(crate) fn init<D: Shared>(&self, m: &mut D, kind: u32) {
        // The low half of the address, as in Linux: the SoCCP and the GPU
        // see the memory elsewhere and go by its layout.
        let start = m.bus_addr_at(self.data).0 as u32;
        let words = [start, kind, self.bytes as u32, PAYLOAD as u32];
        for (i, w) in words.into_iter().enumerate() {
            m.write_u32_le(self.header + 4 + i * 4, w);
        }
    }

    /// linux: `hw_fence_update_queue_helper()`
    pub(crate) fn push<D: Shared, B: Barrier + ?Sized>(
        &self,
        m: &mut D,
        b: &B,
        message: &Message,
    ) -> Result<()> {
        let (read, write) = self.indices(m)?;
        if free(read, write, self.size()) <= WORDS {
            return Err(Invalid::QueueFull.into());
        }
        // The space is ours only once the reader has let go of it.
        b.fence(Fence::Full);
        for (i, w) in message.iter().enumerate() {
            m.write_u32_le(self.message_at(write) + i * 4, *w);
        }
        b.fence(Fence::DmaWrite);
        m.write_u32_le(self.write_at(), next(write, self.size()));
        Ok(())
    }

    /// linux: `hw_fence_read_queue_helper()`
    pub(crate) fn pop<D: Shared, B: Barrier + ?Sized>(
        &self,
        m: &mut D,
        b: &B,
    ) -> Result<Option<Message>> {
        let (read, write) = self.indices(m)?;
        if read == write {
            return Ok(None);
        }
        b.fence(Fence::DmaRead);
        let message = self.message(m, read);
        // The writer may use the space as soon as it sees the index.
        b.fence(Fence::Full);
        m.write_u32_le(self.header + READ, next(read, self.size()));
        Ok(Some(message))
    }

    fn message<D: Shared>(&self, m: &D, index: u32) -> Message {
        core::array::from_fn(|i| m.read_u32_le(self.message_at(index) + i * 4))
    }

    fn put<D: Shared>(&self, m: &mut D, index: u32, message: &Message) {
        for (i, w) in message.iter().enumerate() {
            m.write_u32_le(self.message_at(index) + i * 4, *w);
        }
    }

    /// Set the error of a message that is first or second in the queue, and
    /// bring it to the front (`hw_fence_update_existing_txq_payload()`).
    /// Nobody reads the queue meanwhile.
    pub(crate) fn fail<D: Shared, B: Barrier + ?Sized>(
        &self,
        m: &mut D,
        b: &B,
        handle: u32,
        error: u32,
    ) -> Result<()> {
        let (first, write) = self.indices(m)?;
        b.fence(Fence::Full);
        let second = next(first, self.size());
        for index in [first, second] {
            if index == write {
                break;
            }
            let mut message = self.message(m, index);
            if message[HANDLE] != handle {
                continue;
            }
            message[ERROR] = error;
            if index == second {
                let other = self.message(m, first);
                self.put(m, second, &other);
            }
            self.put(m, first, &message);
            b.fence(Fence::DmaWrite);
            return Ok(());
        }
        Err(Invalid::NotQueued.into())
    }

    /// Messages that fit.
    pub(crate) fn room<D: Shared>(&self, m: &D) -> Result<u32> {
        let (read, write) = self.indices(m)?;
        Ok(free(read, write, self.size()) / WORDS - 1)
    }

    /// The reader has gone: what is in the queue is read.
    /// linux: `hw_fence_utils_reset_queues_helper()`
    pub(crate) fn drop_unread<D: Shared>(&self, m: &mut D) {
        let write = m.read_u32_le(self.header + WRITE);
        if self.watermark {
            m.write_u32_le(self.header + WATERMARK, write);
        }
        m.write_u32_le(self.header + READ, write);
    }

    /// The reader has gone: what is in the queue was never written.
    pub(crate) fn drop_written<D: Shared>(&self, m: &mut D) {
        let read = m.read_u32_le(self.header + READ);
        m.write_u32_le(self.header + WRITE, read);
    }
}
