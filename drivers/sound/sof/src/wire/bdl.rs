//! The code loader's buffer descriptor list (`struct sof_intel_dsp_bdl`,
//! `hda_dsp_stream_setup_bdl()` / `hda_setup_bdle()` in `hda-stream.c`).
//!
//! A code-loader stream has no periods (`period_bytes == 0`): its buffer
//! is one contiguous DMA area, which Linux splits into two halves because
//! the HD Audio spec wants `LVI >= 1` (at least two entries) before the
//! engine runs; an odd size leaves a one-byte third entry without IOC.

/// `sizeof(struct sof_intel_dsp_bdl)`.
pub const ENTRY_SIZE: usize = 16;
/// `HDA_DSP_BDL_SIZE`: the BDL allocation.
pub const BDL_SIZE: usize = 4096;
/// `HDA_DSP_MAX_BDL_ENTRIES`.
pub const MAX_ENTRIES: usize = BDL_SIZE / ENTRY_SIZE;
/// The HD Audio BDL entry address alignment (spec §3.6.2: 128 bytes).
pub const ENTRY_ALIGN: u64 = 128;

/// One BDL entry.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Entry {
    /// Bus address.
    pub addr: u64,
    /// Length in bytes.
    pub len: u32,
    /// Interrupt on completion.
    pub ioc: bool,
}

impl Entry {
    /// `struct sof_intel_dsp_bdl` bytes: `addr_l`, `addr_h`, `size`, `ioc`.
    #[must_use]
    pub const fn to_bytes(self) -> [u8; ENTRY_SIZE] {
        let l = (self.addr as u32).to_le_bytes();
        let h = ((self.addr >> 32) as u32).to_le_bytes();
        let s = self.len.to_le_bytes();
        let i = (self.ioc as u32).to_le_bytes();
        [
            l[0], l[1], l[2], l[3], h[0], h[1], h[2], h[3], s[0], s[1], s[2], s[3], i[0], i[1],
            i[2], i[3],
        ]
    }

    /// Decode (device side).
    #[must_use]
    pub const fn from_bytes(b: [u8; ENTRY_SIZE]) -> Self {
        let l = u32::from_le_bytes([b[0], b[1], b[2], b[3]]) as u64;
        let h = u32::from_le_bytes([b[4], b[5], b[6], b[7]]) as u64;
        Self {
            addr: l | (h << 32),
            len: u32::from_le_bytes([b[8], b[9], b[10], b[11]]),
            ioc: u32::from_le_bytes([b[12], b[13], b[14], b[15]]) & 1 != 0,
        }
    }
}

/// The code loader's list: at most three entries.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ClPlan {
    /// The entries; the first `len` are used.
    pub entries: [Entry; 3],
    /// How many are used (`hstream->frags`).
    pub len: usize,
}

impl ClPlan {
    /// The used entries.
    #[must_use]
    pub fn used(&self) -> &[Entry] {
        &self.entries[..self.len]
    }

    /// `SD_LVI`: the last valid index.
    #[must_use]
    pub const fn lvi(&self) -> u16 {
        (self.len as u16).saturating_sub(1)
    }

    /// Does every entry start on [`ENTRY_ALIGN`]? (Linux relies on the
    /// firmware size being 4 KiB aligned for this.)
    #[must_use]
    pub fn aligned(&self) -> bool {
        self.used().iter().all(|e| e.addr % ENTRY_ALIGN == 0)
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
        entries: [Entry {
            addr: 0,
            len: 0,
            ioc: false,
        }; 3],
        len: n,
    };
    let mut i = 0;
    let mut at = base;
    while i < n {
        let last_small = i == n - 1 && remain != 0;
        let len = if last_small { remain } else { period };
        p.entries[i] = Entry {
            addr: at,
            len,
            ioc: !last_small,
        };
        at += len as u64;
        i += 1;
    }
    Some(p)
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
                Entry {
                    addr: 0x1000,
                    len: 2,
                    ioc: true
                },
                Entry {
                    addr: 0x1002,
                    len: 2,
                    ioc: true
                },
                Entry {
                    addr: 0x1004,
                    len: 1,
                    ioc: false
                },
            ]
        );
        assert!(!p.aligned());
        assert_eq!(cl_plan(0, 1), None);
        assert_eq!(
            Entry::from_bytes(
                Entry {
                    addr: 0x1_2345_6780,
                    len: 9,
                    ioc: true
                }
                .to_bytes()
            ),
            Entry {
                addr: 0x1_2345_6780,
                len: 9,
                ioc: true
            }
        );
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
        fn entries_roundtrip(addr in any::<u64>(), len in any::<u32>(), ioc in any::<bool>()) {
            let e = Entry { addr, len, ioc };
            prop_assert_eq!(Entry::from_bytes(e.to_bytes()), e);
        }
    }
}
