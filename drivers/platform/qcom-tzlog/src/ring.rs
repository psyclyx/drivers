//! Immutable per-source log snapshots. Readers own independent cursors.
//! linux: _disp_log_stats, _disp_log_stats_v2 and __disp_hyp_log_stats.
use crate::{Error, Fault, Invalid, Result};

/// Producer cursor encoding. The offset is in bytes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Width {
    /// Two 16-bit fields.
    Short,
    /// Two 32-bit fields.
    Long,
}
impl Width {
    /// Bytes before the first log character.
    pub const fn bytes(self) -> usize {
        match self {
            Self::Short => 4,
            Self::Long => 8,
        }
    }
    const fn mask(self) -> u32 {
        match self {
            Self::Short => 0xffff,
            Self::Long => u32::MAX,
        }
    }
    /// Decode one little-endian wrap count followed by the byte index.
    pub fn position(self, b: &[u8]) -> Result<Cursor> {
        let Some(first) = b.first_chunk::<4>() else {
            return Err(Fault::Layout.into());
        };
        let pair = u32::from_le_bytes(*first);
        match self {
            Self::Short => Ok(Cursor {
                wrap: pair & 0xffff,
                offset: pair >> 16,
            }),
            Self::Long => Ok(Cursor {
                wrap: pair,
                offset: u32::from_le_bytes(*b[4..].first_chunk::<4>().ok_or(Fault::Layout)?),
            }),
        }
    }
}

/// Retain one per source and consumer. Reset it after a firmware restart.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Cursor {
    /// Producer revolution.
    pub wrap: u32,
    /// Byte index within the ring.
    pub offset: u32,
}

/// Result of a partial or complete copy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Progress {
    /// Bytes copied into caller storage.
    pub copied: usize,
    /// Number skipped because the producer lapped this cursor.
    pub lost: u64,
    /// Number still available in this snapshot.
    pub remaining: usize,
}

/// Checked ring image. The log bytes may be confidential and are never
/// included in diagnostics by this crate.
#[derive(Clone, Copy)]
pub struct Ring<'a> {
    bytes: &'a [u8],
    head: Cursor,
    width: Width,
}

impl<'a> Ring<'a> {
    /// Construct from separate position and data areas.
    pub fn new(width: Width, head: Cursor, bytes: &'a [u8]) -> Result<Self> {
        let cap = u32::try_from(bytes.len()).map_err(|_| Fault::Layout)?;
        if cap == 0 || cap - 1 > width.mask() || head.offset >= cap || head.wrap > width.mask() {
            return Err(Fault::Position.into());
        }
        Ok(Self { bytes, head, width })
    }
    /// Begin at the next byte to be written.
    pub const fn end(self) -> Cursor {
        self.head
    }
    /// Consume available data without blocking. Even one complete
    /// revolution is distinguishable from empty. On overrun leave a
    /// one-byte margin at the producer as in the Linux log reader.
    pub fn read(self, pos: &mut Cursor, out: &mut [u8]) -> Result<Progress> {
        let plan = span(
            self.width,
            *pos,
            self.head,
            self.bytes.len() as u32,
            out.len(),
        )?;
        let first = plan.copied.min(self.bytes.len() - plan.start);
        out[..first].copy_from_slice(&self.bytes[plan.start..plan.start + first]);
        out[first..plan.copied].copy_from_slice(&self.bytes[..plan.copied - first]);
        *pos = plan.next;
        Ok(Progress {
            copied: plan.copied,
            lost: plan.lost,
            remaining: plan.remaining,
        })
    }
}

pub(crate) struct Span {
    pub(crate) start: usize,
    pub(crate) next: Cursor,
    pub(crate) copied: usize,
    pub(crate) lost: u64,
    pub(crate) remaining: usize,
}

pub(crate) fn span(width: Width, pos: Cursor, end: Cursor, cap: u32, limit: usize) -> Result<Span> {
    let mask = width.mask();
    if pos.offset >= cap || pos.wrap > mask {
        return Err(Invalid::Cursor.into());
    }
    if end.offset >= cap || end.wrap > mask {
        return Err(Fault::Position.into());
    }
    let laps = end.wrap.wrapping_sub(pos.wrap) & mask;
    let capacity = u64::from(cap);
    let written = (u64::from(laps) * capacity + u64::from(end.offset))
        .checked_sub(u64::from(pos.offset))
        .ok_or(Error::Device(Fault::Changed))?;
    let available = if written > capacity {
        cap - 1
    } else {
        written as u32
    };
    let start = cursor_before(end, available, cap, mask);
    let copied = (available as usize).min(limit);
    let remaining = available as usize - copied;
    Ok(Span {
        start: start.offset as usize,
        next: cursor_before(end, remaining as u32, cap, mask),
        copied,
        remaining,
        lost: written - u64::from(available),
    })
}
fn cursor_before(end: Cursor, n: u32, cap: u32, mask: u32) -> Cursor {
    if n > end.offset {
        Cursor {
            wrap: end.wrap.wrapping_sub(1) & mask,
            offset: cap - (n - end.offset),
        }
    } else {
        Cursor {
            wrap: end.wrap,
            offset: end.offset - n,
        }
    }
}
