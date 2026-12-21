//! Resident and open-table directories. linux: cl_dsp_read_wt,
//! cs40l26_rom_wt_init and cs40l26_owt_braking_time_get.
use super::{BAD, Entry, ROM_BYTES, ROM_COUNT, Result, word};

const METADATA: u16 = 1 << 10;
const END: u32 = 0x00ff_ffff;

/// At most seven words including the terminator. SVC reports braking
/// duration in 8 kHz samples. Unknown records carry their own word count.
fn metadata(data: &[u8]) -> Result<(usize, Option<u32>)> {
    let mut i = 0;
    let mut svc = None;
    while i < 7 {
        let tag = word(data, i)?;
        i += 1;
        if tag == END {
            return Ok((i, svc));
        }
        let n = ((tag >> 8) & 255) as usize;
        if tag >> 16 == 1 && n == 1 {
            if svc.is_some() {
                return Err(BAD);
            }
            svc = Some(word(data, i)? / 8);
        }
        i += n;
    }
    Err(BAD)
}

/// Validated, borrowed three-word directory and waveform store. A
/// reserved slot is counted but cannot be played or referenced.
#[derive(Clone, Copy, Debug)]
pub struct Table<'a> {
    bytes: &'a [u8],
    count: u8,
    pub(super) rom: bool,
}
impl<'a> Table<'a> {
    /// Check the result of [`Controller::read_rom`](crate::Controller::read_rom).
    pub fn rom(bytes: &'a [u8]) -> Result<Self> {
        if bytes.len() != ROM_BYTES {
            return Err(BAD);
        }
        Self::check(bytes, ROM_COUNT, true)
    }
    /// Parse a terminated tuning table from one unpacked WMDR block.
    pub fn ram(bytes: &'a [u8]) -> Result<Self> {
        if !bytes.len().is_multiple_of(4) {
            return Err(BAD);
        }
        for i in 0..254_u8 {
            if word(bytes, 3 * usize::from(i))? & 255 == 255 {
                return Self::check(bytes, i, false);
            }
        }
        Err(BAD)
    }
    fn check(bytes: &'a [u8], count: u8, rom: bool) -> Result<Self> {
        let start = 3 * usize::from(count) + usize::from(!rom);
        let table = Self { bytes, count, rom };
        for i in 0..count {
            let j = 3 * usize::from(i);
            let flags = word(bytes, j)? >> 8;
            let offset = word(bytes, j + 1)? as usize;
            let len = word(bytes, j + 2)? as usize;
            if len == 0 {
                continue;
            }
            if offset < start || offset + len > bytes.len() / 4 {
                return Err(BAD);
            }
            if !rom && flags & u32::from(METADATA) != 0 {
                metadata(&bytes[4 * (offset + len)..])?;
            }
        }
        Ok(table)
    }
    /// Directory size, including reserved slots and excluding the sentinel.
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Return an occupied slot within the directory.
    pub fn entry(self, index: u8) -> Result<Entry<'a>> {
        if index >= self.count {
            return Err(BAD);
        }
        Entry::at(self.bytes, index)
    }
    /// Braking duration if present in SVC metadata after the RAM data.
    pub fn braking_ms(self, index: u8) -> Result<Option<u32>> {
        let entry = self.entry(index)?;
        if self.rom || entry.flags & METADATA == 0 {
            return Ok(None);
        }
        let start = 4 * word(self.bytes, 3 * usize::from(index) + 1)? as usize;
        Ok(metadata(&self.bytes[start + entry.data.len()..])?.1)
    }
}

/// The live open table packs complete entries back to back. An SVC
/// metadata list, if present, follows each header and precedes its data.
#[derive(Clone, Copy, Debug)]
pub struct Open<'a> {
    bytes: &'a [u8],
    count: u8,
}
impl<'a> Open<'a> {
    /// Validate a snapshot bounded by OWT_BASE_XM and OWT_NEXT_XM,
    /// against the firmware's OWT_NUM_OF_WAVES_XM.
    pub fn parse(bytes: &'a [u8], count: u8) -> Result<Self> {
        if count > 17 {
            return Err(BAD);
        }
        let mut tail = bytes;
        for _ in 0..count {
            Self::next(&mut tail)?;
        }
        if !tail.is_empty() {
            return Err(BAD);
        }
        Ok(Self { bytes, count })
    }
    /// Number of pushed entries.
    pub const fn count(self) -> u8 {
        self.count
    }
    /// Read an occupied slot. A composite body includes its length and
    /// section-count words, as it does in a resident table.
    pub fn entry(self, index: u8) -> Result<Entry<'a>> {
        Ok(self.lookup(index)?.0)
    }
    /// Read a PWLE's SVC braking period in whole milliseconds.
    pub fn braking_ms(self, index: u8) -> Result<Option<u32>> {
        let (entry, ms) = self.lookup(index)?;
        if entry.kind != 12 {
            return Err(BAD);
        }
        Ok(ms)
    }
    fn lookup(self, index: u8) -> Result<(Entry<'a>, Option<u32>)> {
        if index >= self.count {
            return Err(BAD);
        }
        let mut tail = self.bytes;
        for _ in 0..index {
            Self::next(&mut tail)?;
        }
        Self::next(&mut tail)
    }
    fn next(tail: &mut &'a [u8]) -> Result<(Entry<'a>, Option<u32>)> {
        let header = word(tail, 0)?;
        let kind = header as u8;
        let flags = (header >> 8) as u16;
        let offset = word(tail, 1)? as usize;
        let count = word(tail, 2)? as usize;
        if !matches!(kind, 10 | 12) || count == 0 {
            return Err(BAD);
        }
        // Accept the original upload offset and an offset adjusted
        // for metadata or a terminator preceding the stored body.
        let (extra, ms) = if flags & METADATA != 0 {
            metadata(&tail[12..])?
        } else if kind == 12 && word(tail, 3)? == END {
            (1, None)
        } else {
            (0, None)
        };
        if offset != 3 && offset != 3 + extra {
            return Err(BAD);
        }
        let start = 4 * (3 + extra);
        let mut end = start + 4 * count;
        if kind == 10 {
            // A pushed composite omits the length and control words from
            // its size. A resident-style header includes them.
            let short = tail.get(start + 4..end).ok_or(BAD)?;
            if super::visit(short, |_| Ok(())).is_err() {
                end += 8;
                super::visit(tail.get(start + 4..end).ok_or(BAD)?, |_| Ok(()))?;
            }
        }
        let data = tail.get(start..end).ok_or(BAD)?;
        *tail = &tail[end..];
        Ok((Entry { flags, kind, data }, ms))
    }
}
