//! ACPM normal and preemption trace rings. The AP keeps its own rear
//! indices. Neither reading records nor taking a dump writes firmware SRAM.
//! linux: acpm_ipc.c, log_buffer_init and acpm_log_print_buff.
use crate::{
    Controller, Fault, Invalid, Region, Result, Ring,
    error::mailbox,
    regs::{
        LOG_BUF_FRONT, LOG_DATA, LOG_ENTRY_LEN, LOG_ENTRY_SIZE, PREEMPT_LOG_BUF_FRONT,
        PREEMPT_LOG_DATA, PREEMPT_LOG_ENTRY_LEN,
    },
    sram::read,
};
use hw::{Barrier, Fence, Mmio, Reg, Window};

/// Which producer to sample.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Source {
    /// Regular plugin events.
    Normal,
    /// Preempting interrupts, also sampled on an error notification.
    Preempt,
}

/// Keep one per firmware instance and source. Start over after remote reset.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Cursor {
    source: Source,
    rear: u32,
}

impl Cursor {
    /// Begin at slot zero, as on a fresh framework load.
    pub const fn new(source: Source) -> Self {
        Self { source, rear: 0 }
    }

    /// Next unread slot.
    pub const fn position(self) -> u32 {
        self.rear
    }
}

/// Four leading words at the firmware's entry stride.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct Record(pub [u32; 4]);

impl Record {
    /// Producer identifier.
    pub const fn id(self) -> u8 {
        (self.0[0] >> 28) as u8
    }
    /// The record carries three raw arguments instead of a time and string.
    pub const fn raw(self) -> bool {
        self.0[0] & (1 << 27) != 0
    }
    /// LOG_IS_ERR in the firmware header.
    pub const fn error(self) -> bool {
        self.0[0] & (1 << 26) != 0
    }
    /// 56-bit ACPM systick sample.
    pub const fn ticks(self) -> Option<u64> {
        if self.raw() {
            return None;
        }
        Some(((self.0[1] as u64) << 24) | (self.0[0] & 0xff_ffff) as u64)
    }
    /// Firmware's 20,345 ps tick conversion. Split before multiplying to
    /// keep all 56 input bits even at long uptimes.
    pub const fn nanos(self) -> Option<u64> {
        match self.ticks() {
            Some(t) => Some((t / 1000) * 20_345 + (t % 1000) * 20_345 / 1000),
            None => None,
        }
    }
    /// Byte offset of the NUL-terminated message, possibly unaligned.
    pub const fn text_offset(self) -> Option<u32> {
        if self.raw() {
            None
        } else {
            Some(self.0[2] & 0xff_ffff)
        }
    }
}

struct Layout {
    front: Region,
    data: Region,
    count: u32,
    stride: u32,
}

pub(crate) const fn distance(from: u32, to: u32, count: u32) -> u32 {
    if to >= from {
        to - from
    } else {
        count - (from - to)
    }
}

impl<M: Mmio, S: Mmio> Controller<M, S> {
    fn log_layout(&self, source: Source) -> Result<Option<Layout>> {
        let directory = self.directory()?;
        let m = &Window::new(&self.s, self.header.start() as usize);
        let (n, cursor, base) = match source {
            Source::Normal => (LOG_ENTRY_LEN, LOG_BUF_FRONT, LOG_DATA),
            Source::Preempt => (
                PREEMPT_LOG_ENTRY_LEN,
                PREEMPT_LOG_BUF_FRONT,
                PREEMPT_LOG_DATA,
            ),
        };
        let count = read(m, n)?;
        if count == 0 {
            return Ok(None);
        }
        let stride = read(m, LOG_ENTRY_SIZE)?;
        if count < 2 || stride < 16 || stride & 3 != 0 {
            return Err(Fault::Directory.into());
        }
        let bytes = count.checked_mul(stride).ok_or(Fault::Region)?;
        let front = Region::check(read(m, cursor)?, 4, self.cfg.bytes)?;
        let data = Region::check(read(m, base)?, bytes, self.cfg.bytes)?;
        if front.overlaps(data)
            || [front, data].into_iter().any(|r| {
                directory.overlaps(r)
                    || self
                        .slots
                        .iter()
                        .flatten()
                        .any(|s| s.info.regions().any(|q| q.overlaps(r)))
            })
        {
            return Err(Fault::Directory.into());
        }
        Ok(Some(Layout {
            front,
            data,
            count,
            stride,
        }))
    }

    /// Read at most one producer snapshot. Returns `None` if this ring
    /// is absent. The producer has no lap counter. Poll before a full lap
    /// and discard the output on error. Only success advances the cursor.
    pub fn read_log(
        &self,
        h: &impl Barrier,
        cursor: &mut Cursor,
        out: &mut [Record],
    ) -> Result<Option<usize>> {
        let Some(layout) = self.log_layout(cursor.source)? else {
            return Ok(None);
        };
        let count = layout.count;
        if cursor.rear >= count {
            return Err(Fault::Cursor(cursor.rear).into());
        }
        let front = Ring::cursor(&self.s, layout.front, count)?;
        let available = distance(cursor.rear, front, count);
        let n = out.len().min(available as usize);
        if n == 0 {
            return Ok(Some(0));
        }
        h.fence(Fence::DmaRead);
        let mut next = cursor.rear;
        for record in &mut out[..n] {
            let at = layout.data.index(next * layout.stride, 16)?;
            for (i, word) in record.0.iter_mut().enumerate() {
                *word = self.s.read(Reg::new(at + 4 * i));
            }
            next = if next + 1 == count { 0 } else { next + 1 };
        }
        h.fence(Fence::DmaRead);
        let after = Ring::cursor(&self.s, layout.front, count)?;
        // An advancing producer can invalidate the oldest sampled record.
        if distance(front, after, count) >= count - available {
            return Err(Fault::Unstable.into());
        }
        cursor.rear = next;
        Ok(Some(n))
    }

    /// Copy the firmware string excluding its terminator, or return
    /// `None` for a raw record. Never treat firmware bytes as a format.
    pub fn log_text<'a>(
        &self,
        h: &impl Barrier,
        record: Record,
        out: &'a mut [u8],
    ) -> Result<Option<&'a [u8]>> {
        self.directory()?;
        let Some(offset) = record.text_offset() else {
            return Ok(None);
        };
        let mut pos = offset & !3;
        let mut n = 0;
        h.fence(Fence::DmaRead);
        while pos < self.cfg.bytes {
            let word: u32 = self.s.read(Reg::new(pos as usize));
            let skip = offset.saturating_sub(pos) as usize;
            for &b in &word.to_le_bytes()[skip..] {
                if b == 0 {
                    self.port()?.pending().map_err(mailbox)?;
                    return Ok(Some(&out[..n]));
                }
                let Some(byte) = out.get_mut(n) else {
                    self.port()?.pending().map_err(mailbox)?;
                    return Err(Invalid::Size.into());
                };
                *byte = b;
                n += 1;
            }
            pos += 4;
        }
        self.port()?.pending().map_err(mailbox)?;
        Err(Fault::Region.into())
    }

    /// Copy a platform-selected SRAM range into a crash buffer. Call
    /// after stopping producers and before requesting firmware WFI.
    pub fn ramdump(&self, h: &impl Barrier, start: u32, out: &mut [u32]) -> Result<()> {
        let bytes = u32::try_from(core::mem::size_of_val(out)).map_err(|_| Invalid::Size)?;
        let region = Region::check(start, bytes, self.cfg.bytes)?;
        self.read(h, region, 0, out)
    }
}
