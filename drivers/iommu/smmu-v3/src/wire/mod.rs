//! The SMMU's in-memory formats, as pure encode/decode over plain values:
//! the queue position arithmetic shared by every queue, commands, event
//! records, stream table entries, context descriptors, stage-1 LPAE
//! page-table entries, the hitless entry-update planner and the TLB
//! range-invalidation arithmetic. Usable on their own (a trace decoder, a
//! fuzzer); nothing here touches a register or a buffer.
//!
//! Field names are the Linux `#define`s of
//! `drivers/iommu/arm/arm-smmu-v3/arm-smmu-v3.h` and
//! `drivers/iommu/io-pgtable-arm.c` (SMMUv3 architecture specification,
//! IHI 0070, chapters 3–7).

use hw::bits::{Field, mask_u64};

pub mod cd;
pub mod cmd;
pub mod entry;
pub mod event;
pub use iommu::arm::pte;
pub mod queue;
pub mod ste;
pub mod tlbi;

pub use cd::{Cd, Tcr};
pub use cmd::Cmd;
pub use entry::Plan;
pub use event::{Event, EventId};
pub use pte::Pte;
pub use queue::Queue;
pub use ste::Ste;

/// `FIELD_PREP(f, v)`: `v` shifted into `f`, excess bits dropped.
#[inline(always)]
#[must_use]
pub const fn prep(f: Field<u64>, v: u64) -> u64 {
    if f.shift >= 64 {
        return 0;
    }
    (v << f.shift) & mask_u64(f.shift, f.width)
}

/// `FIELD_GET(f, raw)`.
#[inline(always)]
#[must_use]
pub const fn get(f: Field<u64>, raw: u64) -> u64 {
    (raw >> f.shift) & mask_u64(0, f.width)
}

/// The bits of `f`, in place (`GENMASK_ULL`).
#[inline(always)]
#[must_use]
pub const fn mask(f: Field<u64>) -> u64 {
    mask_u64(f.shift, f.width)
}

/// Number of 64-bit words in an STE or a CD (`NUM_ENTRY_QWORDS`).
pub const ENTRY_QWORDS: usize = 8;

/// Read eight little-endian qwords from `bytes` (an STE or CD image).
#[must_use]
pub fn qwords_from_bytes(bytes: &[u8; 64]) -> [u64; ENTRY_QWORDS] {
    let mut q = [0u64; ENTRY_QWORDS];
    for (i, w) in q.iter_mut().enumerate() {
        let mut b = [0u8; 8];
        b.copy_from_slice(&bytes[i * 8..i * 8 + 8]);
        *w = u64::from_le_bytes(b);
    }
    q
}

/// The little-endian bytes of eight qwords.
#[must_use]
pub fn qwords_to_bytes(q: &[u64; ENTRY_QWORDS]) -> [u8; 64] {
    let mut b = [0u8; 64];
    for (i, w) in q.iter().enumerate() {
        b[i * 8..i * 8 + 8].copy_from_slice(&w.to_le_bytes());
    }
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    proptest! {
        #[test]
        fn prep_get_round_trip(lo in 0u32..64, w in 1u32..=64, v in any::<u64>()) {
            prop_assume!(lo + w <= 64);
            let f = Field::<u64>::new(lo, w);
            let max = mask_u64(0, w);
            prop_assert_eq!(get(f, prep(f, v)), v & max);
            prop_assert_eq!(prep(f, v) & !mask(f), 0);
        }

        #[test]
        fn qword_bytes_round_trip(q in any::<[u64; 8]>()) {
            prop_assert_eq!(qwords_from_bytes(&qwords_to_bytes(&q)), q);
        }
    }
}
