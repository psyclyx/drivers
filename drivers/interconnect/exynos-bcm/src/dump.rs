//! Shared-memory sample ABI. linux: exynos-bcm_dbg-dump.h,
//! exynos-bcm_dbg-dump.c and exynos-bcm_dbg-ppmu.c.
use crate::{Fault, Invalid, Mode, Result};
use hw::{ByteSource, DmaBuffer, DmaBytes};
/// Host timestamp preceding all entries.
pub const HEADER: usize = 8;
/// Interval record with ten 32-bit values.
pub const INTERVAL: usize = 48;
/// Accumulator record with ten 64-bit values.
pub const ACCUMULATOR: usize = 88;
/// Record width for the current mode.
#[must_use]
pub const fn stride(mode: Mode) -> usize {
    if matches!(mode, Mode::Accumulator) {
        ACCUMULATOR
    } else {
        INTERVAL
    }
}
/// Offset of a complete record, with the timestamp excluded from the
/// available payload. Firmware may leave padding at the end.
#[must_use]
pub const fn offset(mode: Mode, bytes: usize, index: usize) -> Option<usize> {
    let width = stride(mode);
    if index < bytes.saturating_sub(HEADER) / width {
        Some(HEADER + index * width)
    } else {
        None
    }
}
/// A validated counter record with interval values widened to 64 bits.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Sample {
    /// Monitor index, including bit six on newer firmware.
    pub ip: u8,
    /// Predefined selection active during measurement.
    pub preset: u8,
    /// Sequence number from firmware.
    pub sequence: u32,
    /// Measurement duration in firmware units.
    pub time: u64,
    /// Bus cycles.
    pub cycles: u64,
    /// Eight programmable counters.
    pub counts: [u64; 8],
}
impl Sample {
    /// Parse one complete record. An unset validity bit denotes an empty
    /// entry. The source must be stable for the duration of the read.
    #[inline]
    pub fn parse(
        data: &(impl ByteSource + ?Sized),
        mode: Mode,
        index: usize,
    ) -> Result<Option<Self>> {
        let start = offset(mode, data.len(), index).ok_or(Invalid::Sample)?;
        let header = data.u32_at(start);
        if header >> 31 == 0 {
            return Ok(None);
        }
        let width = if mode == Mode::Accumulator { 8 } else { 4 };
        let word = |i: usize| {
            let off = start + 8 + i * width;
            if width == 8 {
                data.u64_at(off)
            } else {
                u64::from(data.u32_at(off))
            }
        };
        Ok(Some(Self {
            ip: (header & 0x7f) as u8,
            preset: ((header >> 16) & 7) as u8,
            sequence: data.u32_at(start + 4),
            time: word(0),
            cycles: word(1),
            counts: core::array::from_fn(|i| word(i + 2)),
        }))
    }
}
/// Borrowed view of a stopped trace or one completed counter snapshot.
/// All rows in an accumulator view originate from the same request.
pub struct Samples<'a, D> {
    pub(crate) buffer: &'a D,
    pub(crate) mode: Mode,
    pub(crate) monitors: u8,
}
impl<D: DmaBuffer> Samples<'_, D> {
    /// Timestamp supplied with the last stop.
    #[must_use]
    pub fn timestamp(&self) -> u64 {
        self.buffer.read_u64_le(0)
    }
    /// Available slots, including invalid interval entries.
    #[must_use]
    pub fn capacity(&self) -> usize {
        if self.mode == Mode::Accumulator {
            usize::from(self.monitors)
        } else {
            self.buffer.len().saturating_sub(HEADER) / INTERVAL
        }
    }
    /// Read one complete entry with a checked monitor ID.
    #[inline]
    pub fn row(&self, index: usize) -> Result<Option<Sample>> {
        if index >= self.capacity() {
            return Err(Invalid::Sample.into());
        }
        let row = Sample::parse(&DmaBytes(self.buffer), self.mode, index)?;
        if row.is_some_and(|r| {
            r.ip >= self.monitors || self.mode == Mode::Accumulator && usize::from(r.ip) != index
        }) {
            return Err(Fault::Row.into());
        }
        Ok(row)
    }
}
