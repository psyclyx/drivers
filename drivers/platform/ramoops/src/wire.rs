//! Cursor and wrap calculations. linux: persistent_ram_save_old and
//! persistent_ram_write in fs/pstore/ram_core.c.
use crate::{Error, Fault, Invalid, Result};

/// PERSISTENT_RAM_SIG. Trace records also XOR the kernel version.
pub const MAGIC: u32 = 0x4347_4244;
/// On-media cursor and occupied length in bytes, excluding the header.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Header {
    /// Next insertion point.
    pub start: u32,
    /// Number of retained bytes.
    pub size: u32,
}

/// At most two physical fragments, the second starting at offset zero.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Parts {
    /// Offset within the payload.
    pub offset: usize,
    /// Bytes from the offset.
    pub first: usize,
    /// Remaining bytes from the beginning.
    pub second: usize,
}
impl Parts {
    fn split(offset: usize, len: usize, end: usize) -> Self {
        let first = len.min(end - offset);
        Self {
            offset,
            first,
            second: len - first,
        }
    }
}
/// An append retains the last capacity bytes of oversized writes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Append {
    /// Bytes removed from the front of the source.
    pub skip: usize,
    /// Where the retained bytes belong.
    pub parts: Parts,
    /// Header to publish after the payload.
    pub next: Header,
}

impl Header {
    /// No retained bytes.
    pub const EMPTY: Self = Self { start: 0, size: 0 };
    /// Check the same two cursor bounds as persistent_ram_post_init.
    pub const fn valid(self, capacity: u32) -> bool {
        self.start <= self.size
            && self.size <= capacity
            && capacity > 0
            && capacity <= i32::MAX as u32
    }
    /// Select bytes in chronological order, bounded by the bytes remaining.
    pub fn read(self, capacity: u32, from: usize, limit: usize) -> Result<Parts> {
        if !self.valid(capacity) {
            return Err(Error::Device(Fault::Header));
        }
        let used = self.size as usize;
        let left = used
            .checked_sub(from)
            .ok_or(Error::Invalid(Invalid::Range))?;
        // Both addends fit the positive half of a Linux atomic_t.
        let index = self.start as usize + from;
        let at = if index >= used { index - used } else { index };
        Ok(Parts::split(at, left.min(limit), used))
    }
    /// Encode wrap and saturation using a single subtraction.
    pub fn append(self, capacity: u32, len: usize) -> Result<Append> {
        if !self.valid(capacity) {
            return Err(Error::Device(Fault::Header));
        }
        let cap = capacity as usize;
        let keep = len.min(cap);
        // post_init accepts start == size, including a full record.
        // Normalize the boundary before adding a full replacement.
        let start = if self.start == capacity {
            0
        } else {
            self.start as usize
        };
        let end = start + keep;
        let next = Self {
            start: if end >= cap {
                (end - cap) as u32
            } else {
                end as u32
            },
            size: (self.size + keep as u32).min(capacity),
        };
        Ok(Append {
            skip: len - keep,
            parts: Parts::split(start, keep, cap),
            next,
        })
    }
}
