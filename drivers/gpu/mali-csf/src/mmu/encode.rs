//! What the MMU registers and page-table entries hold, as arithmetic.

/// Smallest region a LOCK covers on arch 11, as a power of two (32 KiB).
/// linux: `AS_LOCK_REGION_MIN_SIZE`
pub(crate) const LOCK_MIN_LOG2: u32 = 15;
/// Largest, as a power of two. linux: kbase `KBASE_LOCK_REGION_MAX_SIZE_LOG2`
pub(crate) const LOCK_MAX_LOG2: u32 = 48;

/// The `LOCKADDR` value that covers `va..va + len`: the smallest naturally
/// aligned power of two around it, its base in the high bits and its log2
/// minus one in the low six. `None` for an empty or oversized range.
///
/// linux: `panthor_mmu.c` `pack_region_range()`; kbase `lock_region()`
#[inline]
#[must_use]
pub(crate) const fn lock_region(va: u64, len: u64) -> Option<u64> {
    if len == 0 {
        return None;
    }
    let Some(last) = va.checked_add(len - 1) else {
        return None;
    };
    let differ = 64 - (va ^ last).leading_zeros();
    if differ > LOCK_MAX_LOG2 {
        return None;
    }
    let log2 = if differ < LOCK_MIN_LOG2 {
        LOCK_MIN_LOG2
    } else {
        differ
    };
    Some((va & !((1 << log2) - 1)) | (log2 as u64 - 1))
}

/// The memory types this driver uses. The number is the attribute index in
/// a page-table entry and the byte in `MEMATTR`, so the register and the
/// entries cannot disagree.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum MemoryType {
    /// Not cached by the GPU: whatever the CPU and the GPU share while both
    /// are running.
    Uncached = 0,
    /// Write-back in L2, coherent inside the GPU only.
    Cached = 1,
}

/// Non-cacheable, implementation-defined allocation.
const NC: u8 = 1 << 6 | 3 << 2;
/// Write-back, Mali-internal shareability, allocate on read and write.
/// linux: `mair_to_memattr()` for a device without coherency
const WB: u8 = 2 << 6 | 3 << 2 | 0b11;

/// The `MEMATTR` register: one byte per attribute index. Unused indexes are
/// non-cacheable, which is correct for any memory, only slow.
pub(crate) const MEMATTR: u64 = u64::from_le_bytes([NC, WB, NC, NC, NC, NC, NC, NC]);

/// Access flag. Hardware does not set it, so it is always set here.
const AF: u64 = 1 << 10;
const READ_WRITE: u64 = 1 << 6;
const READ_ONLY: u64 = 3 << 6;
const NO_EXECUTE: u64 = 1 << 54;
const PBHA_SHIFT: u32 = 59;
/// Shared by everything in the GPU. `MEMATTR`'s "Mali-internal" ([`WB`])
/// only says what this means; an entry without it is private to the core
/// that uses it.
const INNER_SHAREABLE: u64 = 3 << 8;

impl MemoryType {
    /// The shareability of its leaf entries.
    ///
    /// Cached memory is always inner shareable, the firmware's own too, as
    /// panthor has it. kbase leaves that to the client except for heap
    /// chunks, and leaves it out for what only the MCU caches, where it
    /// makes no difference.
    ///
    /// Uncached memory has none, as kbase has it on this chip. panthor
    /// writes "outer" there, which comes to the same: no unit has a copy it
    /// would have to share.
    ///
    /// linux: `arm_lpae_prot_to_pte()`, `mair_to_memattr()`; kbase
    /// `kbase_csf_tiler_heap.c` `create_chunk()` and
    /// `kbase_update_region_flags()`
    const fn shareability(self) -> u64 {
        match self {
            Self::Cached => INNER_SHAREABLE,
            Self::Uncached => 0,
        }
    }
}

/// How a range is mapped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Attributes {
    /// Its memory type. The CPU's mapping must agree.
    pub memory: MemoryType,
    /// May the GPU write it?
    pub write: bool,
    /// May shaders and the MCU run it?
    pub execute: bool,
    /// Page-based hardware attribute, 0 to 15: the system cache partition.
    /// 0 is always correct. A partition's number must leave every entry
    /// before the partition is released.
    pub pbha: u8,
}

impl Attributes {
    /// The bits of a leaf entry besides its address and type. `None` when
    /// `pbha` does not fit its field.
    #[inline]
    #[must_use]
    pub const fn encode(self) -> Option<u64> {
        if self.pbha > 15 {
            return None;
        }
        let access = if self.write { READ_WRITE } else { READ_ONLY };
        let execute = if self.execute { 0 } else { NO_EXECUTE };
        let memory = (self.memory as u64) << 2 | self.memory.shareability();
        Some(AF | access | execute | memory | (self.pbha as u64) << PBHA_SHIFT)
    }
}

/// `TRANSCFG` for a 4 KiB table with `va_bits` of input: walks are
/// write-back and allocate on read. `None` when the width has no encoding.
///
/// linux: `panthor_vm_active()`. kbase leaves the input width out.
#[inline]
#[must_use]
pub(crate) const fn transcfg(va_bits: u8) -> Option<u64> {
    if va_bits < 25 || va_bits > 48 {
        return None;
    }
    Some(6 | (55 - va_bits as u64) << 6 | 2 << 24 | 1 << 30)
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn known_values() {
        assert_eq!(lock_region(0x4f000, 0x2000), Some(0x40000 | 16));
        assert_eq!(lock_region(0x1000, 0x1000), Some(14));
        assert_eq!(lock_region(0, 1 << 48), Some(47));
        assert_eq!(lock_region(0, 0), None);
        assert_eq!(lock_region(u64::MAX, 2), None);
        assert_eq!(transcfg(48), Some(0x4200_01c6));
        assert_eq!(MEMATTR, 0x4c4c_4c4c_4c4c_8f4c);
    }

    /// Whole entries, literally: panthor's and the vendor's cached memory is
    /// inner shareable, so that the shader cores and the tiler see each
    /// other's writes; the vendor's uncached memory has no shareability.
    #[test]
    fn known_entries() {
        use MemoryType::{Cached, Uncached};
        let encode = |memory, write, execute| {
            let pbha = 0;
            let a = Attributes {
                memory,
                write,
                execute,
                pbha,
            };
            a.encode().unwrap()
        };
        assert_eq!(encode(Cached, true, false), 0x0040_0000_0000_0744);
        assert_eq!(encode(Cached, false, true), 0x0000_0000_0000_07c4);
        assert_eq!(encode(Uncached, true, false), 0x0040_0000_0000_0440);
        assert_eq!(encode(Uncached, false, true), 0x0000_0000_0000_04c0);
    }

    proptest! {
        #[test]
        fn a_lock_covers_its_range_and_no_smaller_one_would(
            page in 0u64..1 << 36, pages in 1u64..1 << 20,
        ) {
            let (va, len) = (page << 12, pages << 12);
            prop_assume!(va + len <= 1 << 48);
            let lock = lock_region(va, len).unwrap();
            let log2 = (lock & 63) + 1;
            let base = lock & !63;
            prop_assert_eq!(base % (1 << log2), 0);
            prop_assert!(base <= va && va + len <= base + (1 << log2));
            if log2 > 15 {
                let half = 1u64 << (log2 - 1);
                prop_assert_ne!(va / half, (va + len - 1) / half);
            }
        }
    }
}
