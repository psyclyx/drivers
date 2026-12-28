//! Index arithmetic of one ring. Equal indices mean empty, so one word always
//! stays unused.
use crate::{Fault, Result};
/// Unused bytes that tell a full ring from an empty one.
pub const GAP: u32 = 4;
/// A head index, a tail index and `size` data bytes from `base` in the item.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    /// Offset of the head index.
    pub base: u32,
    /// Data bytes, a multiple of four.
    pub size: u32,
}
impl Ring {
    /// Offset of the index of the writer.
    pub const fn head(self) -> usize {
        self.base as usize
    }
    /// Offset of the index of the reader.
    pub const fn tail(self) -> usize {
        self.base as usize + 4
    }
    /// Offset of the first data byte.
    pub const fn data(self) -> usize {
        self.base as usize + 8
    }
    /// Accept an index read from shared memory. The vendor writer can leave
    /// one equal to the size after a padded record, which means zero.
    pub fn index(self, raw: u32) -> Result<u32> {
        if raw > self.size || !raw.is_multiple_of(4) {
            return Err(Fault::Index(raw).into());
        }
        Ok(if raw == self.size { 0 } else { raw })
    }
    /// Bytes the reader has not taken.
    pub const fn used(self, head: u32, tail: u32) -> u32 {
        if head >= tail {
            head - tail
        } else {
            self.size - tail + head
        }
    }
    /// Bytes the writer may add.
    pub const fn free(self, head: u32, tail: u32) -> u32 {
        self.limit() - self.used(head, tail)
    }
    /// Most bytes the ring can hold.
    pub const fn limit(self) -> u32 {
        self.size.saturating_sub(GAP)
    }
    /// Move an index forward by at most the ring size.
    pub const fn advance(self, index: u32, bytes: u32) -> u32 {
        let room = self.size - index;
        if bytes >= room {
            bytes - room
        } else {
            index + bytes
        }
    }
    /// Lengths of the pieces before and after the end of the ring.
    pub const fn split(self, index: u32, bytes: u32) -> (usize, usize) {
        let room = self.size - index;
        if bytes > room {
            (room as usize, (bytes - room) as usize)
        } else {
            (bytes as usize, 0)
        }
    }
}
