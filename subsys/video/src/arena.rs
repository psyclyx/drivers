//! DMA geometry for codecs with 32-bit IOVAs.
use crate::Memory;
use crate::{Error, Result};
use hw::{BusAddr, Segment};

/// Relative byte range. Offsets are measured from the containing
/// arena or slot, as specified by the operation.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Span {
    /// Byte offset of the first active byte.
    pub offset: u32,
    /// Length in bytes.
    pub len: u32,
}

impl Span {
    /// Describe a requested range. Bounds are checked at use.
    #[inline]
    pub const fn new(offset: u32, len: u32) -> Self {
        Self { offset, len }
    }
    /// Whole prefix of a slot.
    #[inline]
    pub const fn prefix(len: u32) -> Self {
        Self::new(0, len)
    }
    /// Can this payload, including an empty one, fit in the containing range?
    #[inline]
    pub const fn fits(self, len: u32) -> bool {
        self.offset <= len && self.len <= len - self.offset
    }
    /// True if both ranges contain a common byte. Arithmetic uses wide ends.
    #[inline]
    pub const fn overlaps(self, other: Self) -> bool {
        self.len != 0
            && other.len != 0
            && (self.offset as u64) < other.offset as u64 + other.len as u64
            && (other.offset as u64) < self.offset as u64 + self.len as u64
    }
}

/// A nonempty, contiguous 32-bit IOVA mapping.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Arena(Segment);

impl Arena {
    /// Validate an external mapping.
    pub const fn new(s: Segment) -> Result<Self> {
        if s.addr.0 > u32::MAX as u64 || s.len == 0 || s.end() > 1u64 << 32 {
            return Err(Error::Buffer);
        }
        Ok(Self(s))
    }
    /// Check the complete address interval of a DMA allocation.
    pub fn of(d: &impl Memory) -> Result<Self> {
        Self::new(Segment::new(
            d.iova(),
            u32::try_from(d.bytes()).map_err(|_| Error::Buffer)?,
        ))
    }
    /// Underlying bus range.
    pub const fn segment(self) -> Segment {
        self.0
    }
    /// Nontruncating base address.
    pub const fn base(self) -> u32 {
        self.0.addr.0 as u32
    }
    /// Number of mapped bytes.
    pub const fn bytes(self) -> u32 {
        self.0.len
    }
    /// Does this mapping intersect another?
    #[inline]
    pub const fn overlaps(self, other: Self) -> bool {
        self.0.addr.0 < other.0.end() && other.0.addr.0 < self.0.end()
    }
    /// Resolve a nonempty relative region.
    #[inline]
    pub const fn resolve(self, span: Span) -> Result<Segment> {
        if span.len == 0 || !span.fits(self.bytes()) {
            return Err(Error::Buffer);
        }
        Ok(Segment::new(
            BusAddr(self.0.addr.0 + span.offset as u64),
            span.len,
        ))
    }
    /// Relative position of a byte inside this mapping.
    pub const fn offset(self, address: u32) -> Option<u32> {
        if address < self.base() || address - self.base() >= self.bytes() {
            return None;
        }
        Some(address - self.base())
    }
    /// Start a monotonic partition plan.
    pub const fn cursor(self) -> Cursor {
        Cursor {
            arena: self,
            used: 0,
        }
    }
}

/// An allocation-free scratch layout cursor. Failed reservations keep
/// the previous position. Alignment applies to the absolute bus address.
#[derive(Debug, Clone, Copy)]
pub struct Cursor {
    arena: Arena,
    used: u32,
}
impl Cursor {
    /// Reserve the next aligned region.
    pub fn take(&mut self, bytes: u32, align: u32) -> Result<Segment> {
        if !align.is_power_of_two() || bytes == 0 {
            return Err(Error::Buffer);
        }
        let next = self.arena.segment().addr.0 + u64::from(self.used);
        let base = next.next_multiple_of(u64::from(align));
        let end = base + u64::from(bytes);
        if end > self.arena.segment().end() {
            return Err(Error::Buffer);
        }
        self.used = (end - self.arena.segment().addr.0) as u32;
        Ok(Segment::new(BusAddr(base), bytes))
    }
    /// Allocated bytes including any gaps.
    pub const fn used(self) -> u32 {
        self.used
    }
    /// Unallocated tail length before further alignment.
    pub const fn remaining(self) -> u32 {
        self.arena.bytes() - self.used
    }
}
