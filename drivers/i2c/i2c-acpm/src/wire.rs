//! Command words from include/soc/google/acpm_mfd.h.
use crate::{Error, Invalid, Result};
/// Bulk data fits the last two words.
pub const BULK: usize = 8;
/// Low byte of word one.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum Function {
    /// Single register read.
    Read,
    /// Single register write.
    Write,
    /// Masked update in firmware.
    Update,
    /// Sequential read.
    BulkRead,
    /// Sequential write.
    BulkWrite,
}

/// Register routing. The upper halfword is owned by ACPM.
pub const fn route(channel: u8, bank: u8, register: u8) -> Result<u32> {
    if channel > 15 || bank > 15 {
        return Err(Error::Invalid(Invalid::Selector));
    }
    Ok(((channel as u32) << 12) | ((bank as u32) << 8) | (register as u32))
}
/// Require the whole transfer to fit the addressed page before submitting.
pub const fn check(reg: u8, len: usize) -> Result<()> {
    if len == 0 || len > 256 - reg as usize {
        return Err(Error::Invalid(Invalid::Range));
    }
    Ok(())
}
/// Pack a consecutive register write in increasing byte order.
pub fn payload(data: &[u8]) -> Result<[u32; 2]> {
    if data.is_empty() || data.len() > BULK {
        return Err(Error::Invalid(Invalid::Range));
    }
    let mut words = [0; 2];
    for (i, &b) in data.iter().enumerate() {
        words[i / 4] |= u32::from(b) << ((i % 4) * 8);
    }
    Ok(words)
}
/// Extract a byte at a valid bulk index.
#[must_use]
pub const fn value(words: [u32; 2], i: usize) -> Option<u8> {
    if i >= BULK {
        None
    } else {
        Some((words[i / 4] >> ((i % 4) * 8)) as u8)
    }
}
/// Single-byte functions carry the low milliseconds of the host clock.
#[must_use]
pub const fn single(header: u32, op: Function, bits: u8, mask: u8, time_ms: u32) -> [u32; 4] {
    [
        header,
        op as u32 | ((bits as u32) << 8) | ((mask as u32) << 16),
        0,
        time_ms,
    ]
}
