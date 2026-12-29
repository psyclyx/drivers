//! What lies where in the region, and the words of an entry
//! (`synx_global.h`).
use crate::{Error, Invalid, Result};

/// `SYNX_GLOBAL_MAX_OBJS`.
pub const ENTRIES: usize = 4096;
/// `SYNX_GLOBAL_MAX_PARENTS`.
pub const PARENTS: usize = 4;
/// The bitmap, then two words for locks that nobody uses.
pub(crate) const TABLE: usize = ENTRIES / 8 + 2 * 4;
/// `sizeof(struct synx_global_coredata)`.
const ENTRY: usize = 40;

/// Words of an entry.
pub(crate) const STATUS: usize = 0;
pub(crate) const HANDLE: usize = 1;
/// References, and in the upper half the parts that are not signalled.
pub(crate) const COUNTS: usize = 2;
/// Who has a reference, and in the upper half who waits.
pub(crate) const CORES: usize = 3;
/// Two joins in each.
pub(crate) const JOINS: usize = 4;
/// `h_hwfence`.
pub(crate) const HARDWARE: usize = 6;
pub(crate) const KEY: usize = 8;

/// How the region is divided.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Layout {
    pub(crate) stride: usize,
}

impl Layout {
    /// linux: `synx_global_mem_init()`
    pub(crate) const fn new(len: usize, custom: u32) -> Result<Self> {
        let stride = if custom == 0 { ENTRY } else { custom as usize };
        let fits = stride >= ENTRY && stride.is_multiple_of(4) && stride <= len;
        if !fits || TABLE + ENTRIES * stride > len {
            return Err(Error::Invalid(Invalid::Region));
        }
        Ok(Self { stride })
    }
    pub(crate) const fn entry(self, index: u16) -> usize {
        TABLE + index as usize * self.stride
    }
}

/// `synx_encode_handle()`: the global flag, who made it, and the entry.
pub(crate) const fn encode(index: u16, core: u32) -> u32 {
    (1 << 4 | core) << 16 | index as u32
}
/// The entry that a handle names, if it can be one of the table's.
pub(crate) const fn index(handle: u32) -> Option<u16> {
    let i = handle as u16;
    if handle >> 20 == 1 && i != 0 && (i as usize) < ENTRIES {
        Some(i)
    } else {
        None
    }
}

/// `SYNX_STATE_SIGNALED_ERROR` up to `SYNX_STATE_SIGNALED_MAX`.
pub(crate) const fn failed(status: u32) -> bool {
    status > crate::status::SUCCESS && status <= crate::status::RESERVED
}
/// The status of a join that was `have` when a part ends with `part`: a
/// failure stays unless another one follows.
pub(crate) const fn join(have: u32, part: u32) -> u32 {
    if have == crate::status::ACTIVE || failed(part) {
        part
    } else {
        have
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Entries are apart and in the region at every size of one.
    #[test]
    fn every_size() {
        const LEN: usize = 1 << 22;
        let mut sizes = 0;
        for custom in 0..=LEN as u32 / 4096 {
            let Ok(l) = Layout::new(LEN, custom) else {
                continue;
            };
            sizes += 1;
            assert_eq!(l.entry(0), TABLE);
            for i in 1..ENTRIES as u16 {
                assert!(l.entry(i) >= l.entry(i - 1) + (KEY + 2) * 4);
            }
            assert!(l.entry(ENTRIES as u16 - 1) + (KEY + 2) * 4 <= LEN);
        }
        assert_eq!(sizes, 1 + (1024 - ENTRY) / 4);
    }
}
