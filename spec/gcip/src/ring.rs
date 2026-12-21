//! Circular queue with an explicit wrap bit.
//!
//! linux: gcip-mailbox.h gcip_circ_queue_cnt, gcip_circ_queue_inc.
//! The wrap bit sits above unused index values. Corrupt indices and
//! backwards progress must not be mistaken for an empty queue.
use crate::{Error, Result};

/// Queue size and ring-position encoding.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Ring {
    entries: u32,
    wrap: u32,
}
impl Ring {
    /// KCI, UCI and inter-IP queues on the DSP.
    pub const DSP: u32 = 1 << 15;
    /// KCI, VII and external mailboxes on the TPU.
    pub const TPU: u32 = 1 << 10;

    /// A queue can hold all entries concurrently. Its actual size
    /// must fit below the wrap bit.
    #[inline]
    pub const fn new(entries: u32, wrap: u32) -> Result<Self> {
        if !wrap.is_power_of_two() || wrap > (1 << 30) || entries == 0 || entries >= wrap {
            return Err(Error::Ring);
        }
        Ok(Self { entries, wrap })
    }
    /// Number of usable entries.
    #[inline]
    pub const fn entries(self) -> u32 {
        self.entries
    }
    /// Wrap marker.
    #[inline]
    pub const fn wrap(self) -> u32 {
        self.wrap
    }
    /// Validate and strip the wrap bit.
    #[inline]
    pub const fn index(self, cursor: u32) -> Result<u32> {
        let value = cursor & !self.wrap;
        if value >= self.entries {
            Err(Error::Ring)
        } else {
            Ok(value)
        }
    }
    /// Advance at most one complete revolution.
    #[inline]
    pub fn advance(self, cursor: u32, n: u32) -> Result<u32> {
        let next = self.index(cursor)?;
        if n > self.entries {
            return Err(Error::Ring);
        }
        let raw = cursor + n;
        if next + n >= self.entries {
            Ok((raw - self.entries) ^ self.wrap)
        } else {
            Ok(raw)
        }
    }
    /// Measure forward distance and reject more than one ring of work.
    #[inline]
    pub fn count(self, head: u32, tail: u32) -> Result<u32> {
        let h = self.index(head)?;
        let t = self.index(tail)?;
        let wrapped = (head ^ tail) & self.wrap != 0;
        let distance = if wrapped { self.entries + t } else { t };
        let n = distance.checked_sub(h).ok_or(Error::Ring)?;
        if n <= self.entries {
            Ok(n)
        } else {
            Err(Error::Ring)
        }
    }
    /// Unoccupied entries.
    #[inline]
    pub fn free(self, head: u32, tail: u32) -> Result<u32> {
        Ok(self.entries - self.count(head, tail)?)
    }
    /// Number of bytes in a densely packed DMA queue.
    pub const fn bytes(self, stride: u32) -> Result<u32> {
        match self.entries.checked_mul(stride) {
            Some(n) if n > 0 => Ok(n),
            _ => Err(Error::Size),
        }
    }
}
