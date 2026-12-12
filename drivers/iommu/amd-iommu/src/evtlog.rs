//! The event log (AMD IOMMU specification §3.3.4, §2.5; Linux `init.c`
//! `alloc_event_buffer()`, `iommu_enable_event_buffer()`, `iommu.c`
//! `iommu_poll_events()`, `iommu_print_event()`).
//!
//! A device-produced ring of 16-byte records: the IOMMU writes at
//! `EVT_TAIL` and advances it; software reads at its head and hands slots
//! back by writing `EVT_HEAD`. [`EventLog::pop`] never waits.
//!
//! Memory ordering: `pop` reads `EVT_TAIL`, issues [`Fence::DmaRead`] (the
//! record is read after the index that announced it), `sync_for_cpu`s and
//! reads the record, clears it (Linux does, to detect erratum 732 next
//! time round), and issues [`Fence::Full`] before handing the slot back.

use hw::{Barrier, DmaBuffer, Fence, Mmio};

use crate::cmdbuf::{MIN_ENTRIES, log_len_code};
use crate::error::{Error, Invalid, Result};
use crate::regs::{LogBase, MMIO_EVT_HEAD_OFFSET, MMIO_EVT_TAIL_OFFSET, PTR_MASK, PTR_SHIFT};
use crate::wire::event::{EVENT_SIZE, Event};

/// What [`EventLog::pop`] found.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Popped {
    /// The next record.
    Event(Event),
    /// The log is empty.
    Empty,
    /// The IOMMU announced a record whose type still reads 0 (AMD erratum
    /// 732: the tail moved before the record was written). Linux retries
    /// for `LOOP_TIMEOUT` microseconds; here the caller pops again later.
    NotWritten,
}

/// The event log: records in caller memory, `EVT_HEAD`/`EVT_TAIL` through
/// `M`.
#[derive(Debug)]
pub struct EventLog<M, D> {
    regs: M,
    buf: D,
    len_code: u8,
    head: u32,
    tail: u32,
}

impl<M: Mmio, D: DmaBuffer> EventLog<M, D> {
    /// An event log over `buf` (4 KiB aligned; the largest power of two
    /// from 256 to 32768 records that fits; Linux uses 512,
    /// `EVTLOG_SIZE_DEF`). The records are cleared. Touches no register.
    pub fn new(regs: M, mut buf: D) -> Result<Self> {
        let len_code = log_len_code(buf.len()).ok_or(Invalid::BufferTooSmall {
            need: MIN_ENTRIES as usize * EVENT_SIZE,
            have: buf.len(),
        })?;
        if !buf.bus_addr().is_aligned(4096) {
            return Err(Invalid::BufferMisaligned { align: 4096 }.into());
        }
        let bytes = EVENT_SIZE << len_code;
        buf.zero(0, bytes);
        buf.sync_for_device(0, bytes);
        Ok(Self {
            regs,
            buf,
            len_code,
            head: 0,
            tail: 0,
        })
    }

    /// The `MMIO_EVT_BUF_OFFSET` value (`iommu_enable_event_buffer()`).
    #[must_use]
    pub fn base_register(&self) -> LogBase {
        LogBase(self.buf.bus_addr().0 & !0xfff).with(LogBase::LEN, u64::from(self.len_code))
    }
    /// Number of record slots.
    #[must_use]
    pub const fn size(&self) -> u32 {
        1 << self.len_code
    }
    /// The software head (next record to read).
    #[must_use]
    pub const fn head(&self) -> u32 {
        self.head
    }
    /// Head and tail back to 0 (the IOMMU's were written 0 with the log
    /// off).
    pub fn reset(&mut self) {
        self.head = 0;
        self.tail = 0;
    }
    /// Give the memory back. The log must be off.
    pub fn into_buffer(self) -> D {
        self.buf
    }

    /// Linux `iommu_poll_events()` one record at a time: the next record,
    /// [`Popped::Empty`], or [`Popped::NotWritten`]. Reads `EVT_TAIL` only
    /// when the shadow says empty; writes `EVT_HEAD` after each record.
    pub fn pop<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Popped> {
        let mask = self.size() - 1;
        if self.head == self.tail {
            let t: u32 = self.regs.read(MMIO_EVT_TAIL_OFFSET);
            if t == u32::MAX {
                return Err(Error::Gone);
            }
            self.tail = ((t & PTR_MASK) >> PTR_SHIFT) & mask;
            if self.head == self.tail {
                return Ok(Popped::Empty);
            }
            b.fence(Fence::DmaRead);
        }
        let off = self.head as usize * EVENT_SIZE;
        self.buf.sync_for_cpu(off, EVENT_SIZE);
        let mut raw = [0u8; EVENT_SIZE];
        self.buf.read_bytes(off, &mut raw);
        let Some(e) = Event::decode(Event::dwords(&raw)) else {
            return Ok(Popped::NotWritten);
        };
        // linux: iommu_print_event() zeroes the entry (erratum 732).
        self.buf.zero(off, EVENT_SIZE);
        self.buf.sync_for_device(off, EVENT_SIZE);
        self.head = (self.head + 1) & mask;
        // The record is read and cleared before the slot is handed back.
        b.fence(Fence::Full);
        self.regs
            .write(MMIO_EVT_HEAD_OFFSET, self.head << PTR_SHIFT);
        Ok(Popped::Event(e))
    }

    /// [`pop`](Self::pop) until the log is empty or a record is not yet
    /// written, handing each event to `f`; the number handled.
    pub fn drain<B: Barrier + ?Sized>(&mut self, b: &B, mut f: impl FnMut(Event)) -> Result<usize> {
        let mut n = 0;
        while let Popped::Event(e) = self.pop(b)? {
            f(e);
            n += 1;
            if n >= self.size() as usize {
                break;
            }
        }
        Ok(n)
    }
}
