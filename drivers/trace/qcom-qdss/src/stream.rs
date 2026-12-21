//! Byte counter paced USB delivery from an ETR circular buffer.
//!
//! linux: coresight-byte-cntr.c, usb_bypass_start, usb_read_work_fn,
//! usb_transfer_small_packet. A partial transfer does not start a new
//! counter period. Keep one period for the writer. When the producer
//! overtakes a slow endpoint, discard the overwritten periods and report
//! only unread bytes as lost.
use crate::{Invalid, Result};
use coresight::Position;

/// Linux allocates this many USB requests. The endpoint owner chooses
/// its own pool and retains each submitted mapping through completion.
pub const LINUX_REQUESTS: usize = 255;

/// Scheduling parameters for the byte counter worker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Config {
    /// Bytes between rising edges. Must divide the ETR buffer size.
    pub period: u32,
    /// How long the host waits for an edge before sampling a partial block.
    pub timeout: core::time::Duration,
}
impl Config {
    /// linux: USB_BLK_SIZE, USB_TIME_OUT.
    pub const LINUX: Self = Self {
        period: 65536,
        timeout: core::time::Duration::from_secs(5),
    };
}

/// Wake reason of the serialized delivery worker.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wake {
    /// Drain all completed periods, e.g. after an edge or request completion.
    Ready,
    /// Send the partial period up to this freshly sampled ETR write pointer.
    Timeout(Position),
}

/// Progress relative to an aligned counter start, which may be anywhere
/// in the ring. A zero-copy borrow from the ETR must never outlive a
/// copy into a separate USB request.
#[derive(Debug)]
pub struct Reader {
    next: Position,
    period: usize,
    complete: usize,
    sent: usize,
}

/// A single bounded delivery. Drop without committing to retry it, for
/// example after a failed submission or a temporary lack of USB credits.
#[derive(Debug)]
#[must_use]
pub struct Packet<'a> {
    reader: &'a mut Reader,
    bytes: usize,
}

impl Reader {
    /// Construct at the live write pointer, while upstream sources are idle.
    /// Use [`crate::Controller::connect`] to arm the associated CSR.
    pub fn new(start: Position, cfg: Config) -> Result<Self> {
        let period = cfg.period as usize;
        if period == 0
            || period & 7 != 0
            || !start.capacity.is_multiple_of(period)
            || start.capacity / period < 2
            || start.offset >= start.capacity
            || start.offset & 3 != 0
            || cfg.timeout.is_zero()
        {
            return Err(Invalid::Stream.into());
        }
        Ok(Self {
            next: start,
            period,
            complete: 0,
            sent: 0,
        })
    }

    /// Count each threshold edge once. Returns the number of unread
    /// bytes lost to overrun. A late edge may cover a block which a
    /// timer has already drained. Processing is constant time even if
    /// the writer has crossed the entire ring many times.
    #[inline]
    pub fn on_irq(&mut self, edges: u32) -> u64 {
        let keep = self.next.capacity / self.period - 1;
        let pending = self.complete as u64 + u64::from(edges);
        let skipped = pending.saturating_sub(keep as u64);
        self.complete = pending.min(keep as u64) as usize;
        if skipped == 0 {
            self.finish_period();
            return 0;
        }
        // skipped <= edges and period <= u32::MAX.
        let lost = skipped * self.period as u64 - self.sent as u64;
        self.advance((lost % self.next.capacity as u64) as usize);
        self.sent = 0;
        lost
    }

    #[inline]
    fn advance(&mut self, bytes: usize) {
        let tail = self.next.capacity - self.next.offset;
        self.next.offset = if bytes < tail {
            self.next.offset + bytes
        } else {
            bytes - tail
        };
    }

    #[inline]
    fn finish_period(&mut self) {
        if self.sent == self.period && self.complete != 0 {
            self.complete -= 1;
            self.sent = 0;
        }
    }

    /// Prepare at most one period, capped to the caller's transfer
    /// buffer. Supply a positive whole number of words. Apply all
    /// pending edges before sampling a timeout. Do not reuse a timeout
    /// sample after handing in another edge.
    #[inline]
    pub fn packet(&mut self, wake: Wake, limit: usize) -> Result<Option<Packet<'_>>> {
        if limit == 0 || limit & 3 != 0 {
            return Err(Invalid::Stream.into());
        }
        let mut bytes = (self.period - self.sent).min(limit);
        if let Wake::Timeout(pos) = wake {
            if pos.capacity != self.next.capacity
                || pos.offset >= pos.capacity
                || pos.offset & 3 != 0
            {
                return Err(Invalid::Stream.into());
            }
            if self.complete == 0 {
                let available = if pos.offset >= self.next.offset {
                    pos.offset - self.next.offset
                } else {
                    (pos.capacity - self.next.offset) + pos.offset
                };
                bytes = bytes.min(available);
            }
        } else if self.complete == 0 {
            return Ok(None);
        }
        if bytes == 0 {
            return Ok(None);
        }
        Ok(Some(Packet {
            reader: self,
            bytes,
        }))
    }
}
impl Packet<'_> {
    /// Logical ETR position to read.
    #[inline]
    #[must_use]
    pub const fn start(&self) -> Position {
        self.reader.next
    }

    /// Number of bytes to copy before handing the request to USB.
    #[inline]
    #[must_use]
    pub const fn bytes(&self) -> usize {
        self.bytes
    }

    /// Advance once, after successfully queuing the USB request.
    #[inline]
    pub fn commit(self) {
        self.reader.advance(self.bytes);
        self.reader.sent += self.bytes;
        self.reader.finish_period();
    }
}
