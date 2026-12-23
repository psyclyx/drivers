//! Single producer, single consumer circular queues.
//!
//! Index values, capacity and transfer sizes are in dwords. Arithmetic
//! follows `hfi_common.c` `__write_queue` and `__read_queue`. The
//! capacity is allowed to be any representable number of whole dwords
//! including the non-power-of-two Linux default.
use crate::{Error, Result, message_words, packet_words};

/// Snapshot of a length-prefixed packet queue.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ring {
    cap: u32,
    read: u32,
    write: u32,
}
/// A packet split into tail and head copies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer {
    /// Index for the first transfer.
    pub index: u32,
    /// Dwords from the index up to the end of the ring.
    pub first: u32,
    /// Remaining dwords at offset zero.
    pub second: u32,
    /// Index to publish when both copies complete.
    pub next: u32,
}

impl Ring {
    /// Validate capacity and both untrusted indices.
    #[inline]
    pub const fn new(cap: u32, read: u32, write: u32) -> Result<Self> {
        if cap < 3 || cap > u32::MAX / 4 || read >= cap || write >= cap {
            return Err(Error::Ring);
        }
        Ok(Self { cap, read, write })
    }
    /// Queued dwords.
    #[inline]
    pub const fn used(self) -> u32 {
        if self.write >= self.read {
            self.write - self.read
        } else {
            self.cap - self.read + self.write
        }
    }
    /// Writable dwords with a one-slot gap.
    #[inline]
    pub const fn free(self) -> u32 {
        self.cap - 1 - self.used()
    }
    /// First unread index if available.
    #[inline]
    pub const fn front(self) -> Option<u32> {
        if self.read == self.write {
            None
        } else {
            Some(self.read)
        }
    }
    #[inline]
    fn transfer(self, index: u32, len: u32) -> Transfer {
        let first = (self.cap - index).min(len);
        let second = len - first;
        let next = if first + index == self.cap {
            second
        } else {
            first + index
        };
        Transfer {
            index,
            first,
            second,
            next,
        }
    }
    /// Check byte size and plan a write.
    #[inline]
    pub fn push(self, bytes: u32) -> Result<Transfer> {
        let n = packet_words(bytes)?;
        if n > self.free() {
            return Err(Error::Space);
        }
        Ok(self.transfer(self.write, n))
    }
    /// Check the front packet's byte length against published data.
    #[inline]
    pub fn pop(self, bytes: u32) -> Result<Transfer> {
        let n = message_words(bytes)?;
        if n > self.used() {
            return Err(Error::Length);
        }
        Ok(self.transfer(self.read, n))
    }
}
