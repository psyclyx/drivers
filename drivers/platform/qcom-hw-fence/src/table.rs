//! One entry of the fence table (`struct msm_hw_fence`).
use crate::{Fence, Shared};
use hw::Barrier;

pub(crate) const VALID: usize = 0;
pub(crate) const ERROR: usize = 4;
pub(crate) const CONTEXT: usize = 8;
pub(crate) const SEQNO: usize = 16;
pub(crate) const WAITERS: usize = 24;
pub(crate) const OWNER: usize = 32;
pub(crate) const LOCK: usize = 40;
pub(crate) const FLAGS: usize = 48;
pub(crate) const PARENTS: usize = 56;
pub(crate) const PARENT_COUNT: usize = 80;
pub(crate) const PENDING: usize = 84;
pub(crate) const CREATED: usize = 88;
pub(crate) const WAITED: usize = 104;
pub(crate) const REFERENCES: usize = 112;
pub(crate) const SYNX: usize = 116;
pub(crate) const CLIENT_DATA: usize = 120;

/// `MSM_HW_FENCE_FLAG_SIGNAL`.
pub(crate) const SIGNALLED: u64 = 1;
/// `HW_FENCE_FCTL_REFCOUNT`: the SoCCP will signal it.
pub(crate) const CONTROLLER: u32 = 1 << 31;
/// `HW_FENCE_DMA_FENCE_REFCOUNT`: the kernel's own fence stands behind it.
pub(crate) const NATIVE: u32 = 1 << 30;
/// `HW_FENCE_HLOS_REFCOUNT_MASK`: this side's references.
pub(crate) const COUNT: u32 = NATIVE - 1;
/// `HW_FENCE_INVALID_PARENT_FENCE`.
const NO_PARENT: u64 = u64::MAX;
/// `MSM_HW_FENCE_MAX_JOIN_PARENTS`. The last place stays empty, in Linux
/// too.
pub(crate) const PLACES: usize = 3;

/// What this side writes in a lock, and what the SoCCP does.
pub(crate) const OURS: u32 = 1;
pub(crate) const THEIRS: u32 = 2;

/// `HW_FENCE_*_CLIENT_ID`: owners that are no clients.
pub(crate) const JOIN: u32 = u32::MAX;
pub(crate) const SYNX_OWNED: u32 = u32::MAX - 1;
pub(crate) const NATIVE_OWNED: u32 = u32::MAX - 2;

/// The references that are left when one of a kind is given back, or none
/// if there is none to give.
pub(crate) const fn give(references: u32, kind: u32) -> Option<u32> {
    if references & kind == 0 {
        None
    } else if kind == COUNT {
        Some(references - 1)
    } else {
        Some(references & !kind)
    }
}

/// Everything but [`VALID`] and [`LOCK`] as in an entry nobody uses.
/// linux: `_cleanup_hw_fence()`
pub(crate) fn clear<D: Shared, B: Barrier + ?Sized>(m: &mut D, b: &B, at: usize) {
    m.write_u32_le(at + ERROR, 0);
    b.fence(hw::Fence::DmaWrite);
    for field in (CONTEXT..LOCK).chain(FLAGS..PARENTS).step_by(8) {
        m.write_u64_le(at + field, 0);
    }
    for i in 0..PLACES {
        m.write_u64_le(at + PARENTS + i * 8, NO_PARENT);
    }
    for field in (PARENT_COUNT..CLIENT_DATA + 8).step_by(8) {
        m.write_u64_le(at + field, 0);
    }
}

/// Whether the entry is this fence's.
pub(crate) fn is<D: Shared>(m: &D, at: usize, fence: &Fence) -> bool {
    m.read_u32_le(at + VALID) != 0
        && m.read_u64_le(at + CONTEXT) == fence.context
        && m.read_u64_le(at + SEQNO) == fence.seqno
}

/// Whether it was signalled. The kernel sets the flag for a join. Whether
/// the `SoCCP` does is not in the sources, so the count decides as well.
pub(crate) fn signalled<D: Shared>(m: &D, at: usize) -> bool {
    m.read_u64_le(at + FLAGS) & SIGNALLED != 0
        || (m.read_u32_le(at + OWNER) == JOIN && m.read_u32_le(at + PENDING) == 0)
}
