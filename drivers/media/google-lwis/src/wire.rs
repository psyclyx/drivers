//! Typed I/O commands from `lwis_commands.h`. Batch bytes and
//! scalar read results use little-endian native register order.
use crate::{Invalid, Register, Result};
use core::time::Duration;
use hw::Instant;

/// Mask-value pair for modify, assert or poll.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Check {
    /// Register or subword.
    pub reg: Register,
    /// Right-aligned field mask.
    pub mask: u64,
    /// Desired bits.
    pub value: u64,
}
impl Check {
    /// A masked comparison in register coordinates.
    #[must_use]
    pub const fn new(reg: Register, mask: u64, value: u64) -> Self {
        Self { reg, mask, value }
    }
    /// Ignore bits outside the mask, including in the requested value.
    #[inline]
    #[must_use]
    pub const fn accepts(self, word: u64) -> bool {
        (word ^ self.value) & self.mask == 0
    }
}

/// One register transaction entry. Program storage is borrowed through
/// completion. Timed entries may only run in worker context.
#[derive(Debug, Clone, Copy)]
pub enum Entry<'a> {
    /// Append a scalar read to the response.
    Read(Register),
    /// Replace a register or subword.
    Write(Register, u64),
    /// Masked read-modify-write.
    Modify(Check),
    /// Fail immediately on a mismatch.
    Assert(Check),
    /// Recheck until the selected field matches.
    Poll {
        /// Expected bits.
        check: Check,
        /// Maximum time to wait.
        timeout: Duration,
        /// Use the shorter Linux polling interval.
        short: bool,
    },
    /// Wait a fixed duration.
    Wait(Duration),
    /// Read consecutive native words into the response.
    ReadBatch {
        /// Aligned first word.
        start: Register,
        /// Byte count.
        bytes: usize,
    },
    /// Write native words from a contiguous byte slice.
    WriteBatch {
        /// Aligned first word.
        start: Register,
        /// Whole native words.
        data: &'a [u8],
        /// Repeatedly write the same port, e.g. a FIFO.
        fixed: bool,
    },
    /// Copy bytes to a CPU-owned, enrolled command buffer.
    WriteBuffer {
        /// Entry in the caller's buffer slice.
        index: usize,
        /// Destination byte offset.
        offset: usize,
        /// Bytes to stage.
        data: &'a [u8],
    },
    /// Reserved, intentionally skipped operation.
    Ignore,
}

/// Read response capacity required by a program.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Need {
    /// Number of read descriptors.
    pub reads: usize,
    /// Total size of the result byte array.
    pub bytes: usize,
}
impl Need {
    pub(crate) fn add(&mut self, len: usize) -> Result<()> {
        let bytes = self.bytes.checked_add(len).ok_or(Invalid::Results)?;
        self.reads = self.reads.checked_add(1).ok_or(Invalid::Results)?;
        self.bytes = bytes;
        Ok(())
    }
}

/// Last fully completed entry and valid prefix of response storage.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct Progress {
    /// Number of completed entries, including ignored entries.
    pub completed: usize,
    /// Complete result records and bytes.
    pub used: Need,
}
impl Progress {
    /// Linux completion index. `None` means nothing completed.
    #[must_use]
    pub const fn last(self) -> Option<usize> {
        self.completed.checked_sub(1)
    }
}

/// One scalar or batch read descriptor.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Read {
    /// Source register.
    pub reg: Register,
    /// Time immediately before this read.
    pub at: Instant,
    /// Byte offset in [`Response::bytes`].
    pub start: usize,
    /// Number of result bytes.
    pub bytes: usize,
}
impl Read {
    /// Unused descriptor for initializing caller storage.
    pub const EMPTY: Self = Self {
        reg: Register::dword(0, 0),
        at: Instant::ZERO,
        start: 0,
        bytes: 0,
    };
    /// Retrieve only the referenced bytes.
    #[must_use]
    pub fn get(self, bytes: &[u8]) -> Option<&[u8]> {
        bytes.get(self.start..self.start.checked_add(self.bytes)?)
    }
    /// Decode one scalar response.
    #[must_use]
    pub fn scalar(self, bytes: &[u8]) -> Option<u64> {
        if self.bytes != self.reg.width.bytes() {
            return None;
        }
        let mut raw = [0; 8];
        raw[..self.bytes].copy_from_slice(self.get(bytes)?);
        Some(u64::from_le_bytes(raw))
    }
}

/// Caller-owned read descriptors and result bytes. After a failed
/// program only the prefix named by [`Progress::used`] is valid.
pub struct Response<'a> {
    /// One descriptor for each scalar or batch read.
    pub records: &'a mut [Read],
    /// Concatenated result payloads.
    pub bytes: &'a mut [u8],
}
impl<'a> Response<'a> {
    /// Lend both pieces of storage.
    pub const fn new(records: &'a mut [Read], bytes: &'a mut [u8]) -> Self {
        Self { records, bytes }
    }
    /// Response for a write-only program.
    #[must_use]
    pub const fn empty() -> Self {
        Self::new(&mut [], &mut [])
    }
    pub(crate) fn check(&self, need: Need) -> Result<()> {
        if self.records.len() < need.reads || self.bytes.len() < need.bytes {
            return Err(Invalid::Results.into());
        }
        Ok(())
    }
}
