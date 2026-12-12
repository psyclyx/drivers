//! The code loader's buffer descriptor list (`struct sof_intel_dsp_bdl`,
//! `hda_dsp_stream_setup_bdl()` / `hda_setup_bdle()` in `hda-stream.c`).
//!
//! A code-loader stream has no periods (`period_bytes == 0`): its buffer
//! is one contiguous DMA area, which Linux splits into two halves because
//! the HD Audio spec wants `LVI >= 1` (at least two entries) before the
//! engine runs; an odd size leaves a one-byte third entry without IOC.
//!
//! The entry itself (`struct sof_intel_dsp_bdl`) is the HD Audio BDL entry,
//! [`BdlEntry`] from `hda-spec`.

use hda_spec::{BDL_ALIGN, BDL_ENTRY_SIZE, BdlEntry};

/// `HDA_DSP_BDL_SIZE`: the BDL allocation.
pub const BDL_SIZE: usize = 4096;
/// `HDA_DSP_MAX_BDL_ENTRIES`.
pub const MAX_ENTRIES: usize = BDL_SIZE / BDL_ENTRY_SIZE;

/// The code loader's list: at most three entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClPlan {
    /// The entries; the first `len` are used.
    pub entries: [BdlEntry; 3],
    /// How many are used (`hstream->frags`).
    pub len: usize,
}

impl ClPlan {
    /// The used entries.
    #[must_use]
    pub fn used(&self) -> &[BdlEntry] {
        &self.entries[..self.len]
    }

    /// `SD_LVI`: the last valid index.
    #[must_use]
    pub const fn lvi(&self) -> u16 {
        (self.len as u16).saturating_sub(1)
    }

    /// Does every entry start on [`BDL_ALIGN`]? (Linux relies on the
    /// firmware size being 4 KiB aligned for this.)
    #[must_use]
    pub fn aligned(&self) -> bool {
        self.used().iter().all(|e| e.aligned())
    }
}

/// `hda_dsp_stream_setup_bdl()` for a contiguous code-loader buffer of
/// `size` bytes at `base` (`period_bytes = bufsize / 2`, IOC on full
/// periods because `no_ipc_position` holds on HD Audio DSPs). `None` for
/// an empty or single-byte buffer, which Linux would describe with a
/// zero-length entry.
#[must_use]
pub const fn cl_plan(base: u64, size: u32) -> Option<ClPlan> {
    if size < 2 {
        return None;
    }
    let period = size / 2;
    // `periods = bufsize / period_bytes`, plus one for a remainder: two or
    // three (three equal ones only for a three-byte buffer).
    let remain = size % period;
    let n = (size / period) as usize + (remain != 0) as usize;
    let mut p = ClPlan {
        entries: [BdlEntry::new(0, 0, false); 3],
        len: n,
    };
    let mut i = 0;
    let mut at = base;
    while i < n {
        let last_small = i == n - 1 && remain != 0;
        let len = if last_small { remain } else { period };
        p.entries[i] = BdlEntry::new(at, len, !last_small);
        at += len as u64;
        i += 1;
    }
    Some(p)
}

/// `HDA_SKL_CLDMA_MAX_BUFFER_SIZE` (`32 * PAGE_SIZE`): Skylake's code-loader
/// DMA buffer.
pub const SKL_CLDMA_MAX_BUFFER: u32 = 32 * 4096;

/// The Skylake code-loader DMA buffer for an image buffer of `len` bytes:
/// [`SKL_CLDMA_MAX_BUFFER`] (Linux's size) or less when the caller's
/// buffer is smaller, a multiple of [`BDL_ALIGN`] so every chunk keeps
/// the next one aligned. `None` below one aligned unit.
#[must_use]
pub const fn skl_buffer(len: usize) -> Option<u32> {
    let n = if len > SKL_CLDMA_MAX_BUFFER as usize {
        SKL_CLDMA_MAX_BUFFER
    } else {
        len as u32
    };
    let n = n & !(BDL_ALIGN as u32 - 1);
    if n == 0 { None } else { Some(n) }
}

/// One fill of the Skylake code-loader buffer (`cl_skl_cldma_copy_to_buf()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Chunk {
    /// Offset in the payload.
    pub offset: u32,
    /// Bytes copied into the buffer and handed over with `SPIB`.
    pub len: u32,
    /// The last fill: no completion interrupt is enabled or awaited for it
    /// (`bytes_left <= bufsize`, even when it fills the buffer).
    pub last: bool,
}

/// The fill after `done` bytes of a `total`-byte payload through a
/// `bufsize`-byte buffer: a full buffer while more than one buffer is
/// left, then the rest. `None` when nothing is left (or the buffer is
/// empty).
#[must_use]
pub const fn skl_chunk(total: u32, done: u32, bufsize: u32) -> Option<Chunk> {
    if bufsize == 0 || done >= total {
        return None;
    }
    let left = total - done;
    let last = left <= bufsize;
    Some(Chunk {
        offset: done,
        len: if last { left } else { bufsize },
        last,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_split() {
        let p = cl_plan(0x1000_0000, 0x10000).unwrap();
        assert_eq!(p.len, 2);
        assert_eq!(p.lvi(), 1);
        assert_eq!(p.entries[1].addr, 0x1000_8000);
        assert!(p.aligned());
        let p = cl_plan(0x1000, 5).unwrap();
        assert_eq!(
            p.used(),
            [
                BdlEntry {
                    addr: 0x1000,
                    len: 2,
                    ioc: true
                },
                BdlEntry {
                    addr: 0x1002,
                    len: 2,
                    ioc: true
                },
                BdlEntry {
                    addr: 0x1004,
                    len: 1,
                    ioc: false
                },
            ]
        );
        assert!(!p.aligned());
        assert_eq!(cl_plan(0, 1), None);
        // cl_skl_cldma_copy_to_buf(): 128 KiB fills, the rest last; a
        // payload of exactly one buffer is one last fill.
        let b = skl_buffer(1 << 20).unwrap();
        assert_eq!(b, 0x2_0000);
        assert_eq!(
            skl_chunk(0x3_0000, 0, b),
            Some(Chunk {
                offset: 0,
                len: b,
                last: false
            })
        );
        assert_eq!(
            skl_chunk(0x3_0000, b, b),
            Some(Chunk {
                offset: b,
                len: 0x1_0000,
                last: true
            })
        );
        assert_eq!(skl_chunk(b, 0, b).map(|c| c.last), Some(true));
        assert_eq!(skl_chunk(5, 5, b), None);
        assert_eq!(skl_buffer(127), None);
        assert_eq!(skl_buffer(0x1234), Some(0x1200));
    }

    proptest! {
        #[test]
        fn plan_covers_the_buffer_contiguously(base in 0u64..(1 << 48), size in 2u32..) {
            let p = cl_plan(base, size).unwrap();
            prop_assert!(p.len == 2 || p.len == 3);
            let mut at = base;
            for e in p.used() {
                prop_assert_eq!(e.addr, at);
                prop_assert!(e.len > 0);
                at += e.len as u64;
            }
            prop_assert_eq!(at, base + size as u64);
            prop_assert_eq!(p.len == 3, size % 2 == 1);
        }

        #[test]
        fn skl_chunks_partition_the_payload(total in 1u32..(1 << 22), buf in 1usize..(1 << 18)) {
            let Some(b) = skl_buffer(buf) else {
                prop_assert!(buf < BDL_ALIGN as usize);
                return Ok(());
            };
            prop_assert!(b <= SKL_CLDMA_MAX_BUFFER && b as usize <= buf && b % 128 == 0);
            let (mut done, mut n) = (0u32, 0u32);
            while let Some(c) = skl_chunk(total, done, b) {
                prop_assert_eq!(c.offset, done);
                prop_assert!(c.len > 0 && c.len <= b);
                prop_assert_eq!(c.last, done + c.len == total);
                prop_assert!(c.last || c.len == b);
                done += c.len;
                n += 1;
            }
            prop_assert_eq!(done, total);
            prop_assert_eq!(n, total.div_ceil(b));
        }
    }
}
