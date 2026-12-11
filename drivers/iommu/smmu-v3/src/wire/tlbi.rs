//! Which TLBI commands invalidate a range of a stage-1 address space
//! (Linux `arm_smmu_tlbi_calc_range()`, `arm_smmu_range_inv_init_end()`,
//! `arm_smmu_tlbi_add_range_cmd()`, `arm_smmu_tlbi_calc_single()`,
//! `arm_smmu_inv_to_cmdq_batch()`; IHI 0070 §4.4.1 "TLB invalidation range
//! semantics").
//!
//! With range invalidation (`IDR3.RIL`) a range of `num_tg` granules is
//! covered by at most two commands of `(NUM + 1) * 2^SCALE` granules each:
//! the largest representable span from the start that does not overshoot,
//! and the smallest one anchored at the end that covers the rest. Without
//! it there is one command per leaf entry, and past 512 of them (or for a
//! range too large to express) the whole ASID is invalidated instead.

use super::cmd::{CMDQ_OP_TLBI_NH_ASID, CMDQ_OP_TLBI_NH_VA, CMDQ_TLBI_RANGE_NUM_MAX, Cmd, Va};

/// `arm_smmu_tlbi_calc_single()`'s limit on per-entry commands.
pub const MAX_SINGLE_OPS: u64 = 512;

/// One invalidation request: what [`Domain::unmap`](crate::Domain::unmap)
/// reports.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request {
    /// The address space.
    pub asid: u16,
    /// Start of the range (granule aligned).
    pub iova: u64,
    /// Bytes.
    pub size: u64,
    /// The size of the leaf entries that changed (`iopte_size`): 4 KiB,
    /// 2 MiB or 1 GiB, a hint for `TTL`.
    pub leaf_size: u64,
    /// Only leaf entries changed (`leaf_only`); `false` when a table was
    /// unlinked and walk caches must go too.
    pub leaf: bool,
    /// Every leaf that changed was `leaf_size` bytes, so the `TTL` level
    /// hint is exact (an unmap that met several sizes sets no hint).
    pub uniform: bool,
}

/// One range invalidation in granules (`struct arm_smmu_range_inv`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RangeInv {
    /// First granule.
    pub start_tg: u64,
    /// Granules / `2^scale` (a plain count, 0..=32; 0 = none).
    pub num: u64,
    /// `SCALE`.
    pub scale: u32,
}

impl RangeInv {
    /// Granules covered.
    #[must_use]
    pub const fn span(&self) -> u64 {
        self.num << self.scale
    }
}

/// `fls64()`: one more than the index of the highest set bit; 0 for 0.
#[inline(always)]
const fn fls64(x: u64) -> u32 {
    64 - x.leading_zeros()
}

/// `arm_smmu_range_inv_calc_scale()`.
#[inline]
#[must_use]
pub const fn calc_scale(num_tg: u64) -> u32 {
    fls64((num_tg - 1) / (CMDQ_TLBI_RANGE_NUM_MAX + 1))
}

/// `arm_smmu_range_inv_init_end()`: the smallest range invalidation
/// covering `num_tg` granules and ending at `last_tg`.
#[inline]
#[must_use]
pub const fn init_end(last_tg: u64, num_tg: u64) -> RangeInv {
    if num_tg == 0 {
        return RangeInv {
            start_tg: 0,
            num: 0,
            scale: 0,
        };
    }
    let scale = calc_scale(num_tg);
    let num = num_tg.div_ceil(1 << scale);
    RangeInv {
        start_tg: last_tg - ((num << scale) - 1),
        num,
        scale,
    }
}

/// `arm_smmu_tlbi_calc_range()` without the SVA single-range variant:
/// the (at most two) ranges covering granules `first_tg..=last_tg`, or
/// `None` when the range is too large for one command.
#[inline]
#[must_use]
pub const fn calc_range(first_tg: u64, last_tg: u64) -> Option<(RangeInv, RangeInv)> {
    let num_tg = last_tg - first_tg + 1;
    let scale = calc_scale(num_tg);
    if scale > 31 {
        return None;
    }
    let first = RangeInv {
        start_tg: first_tg,
        num: num_tg >> scale,
        scale,
    };
    let trail = init_end(last_tg, num_tg - (first.num << scale));
    Some((first, trail))
}

/// `TTL` for leaves of `leaf_size` bytes with a 4 KiB granule
/// (`4 - ((ilog2(iopte_size) - 3) / (tgsz_lg2 - 3))`): 3 for 4 KiB, 2 for
/// 2 MiB, 1 for 1 GiB.
#[inline]
#[must_use]
pub const fn ttl_for(leaf_size: u64) -> u8 {
    if leaf_size < 1 << 12 || leaf_size > 1 << 30 || !leaf_size.is_power_of_two() {
        return 0;
    }
    let lg = leaf_size.ilog2();
    (4 - (lg - 3) / 9) as u8
}

/// `arm_smmu_tlbi_add_range_cmd()`'s fields for one range with a 4 KiB
/// granule (`TG = 1`): drop the `TTL` hint where the address is not
/// aligned to that level's block, and make a single granule with no hint a
/// plain (non-range) command, which the architecture requires.
#[inline]
#[must_use]
pub const fn range_va(r: &RangeInv, leaf: bool, ttl: u8) -> Va {
    const TG_4K: u8 = 1;
    let addr = r.start_tg << 12;
    let num = r.num - 1;
    let mut ttl = ttl;
    if ttl != 0 {
        let lg = 12 + 9 * (3 - ttl as u32);
        if addr & ((1 << lg) - 1) != 0 {
            ttl = 0;
        }
    }
    let tg = if num == 0 && r.scale == 0 && ttl == 0 {
        0
    } else {
        TG_4K
    };
    Va {
        addr,
        leaf,
        ttl,
        tg,
        num: num as u8,
        scale: r.scale as u8,
    }
}

/// The commands for one request.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Tlbi {
    /// `TLBI_NH_ASID`: the whole address space.
    All(Cmd),
    /// One or two range commands.
    Ranges([Cmd; 2], u8),
    /// One `TLBI_NH_VA` per leaf entry: `count` commands from `iova`,
    /// `step` bytes apart.
    Single {
        /// The address space.
        asid: u16,
        /// First address.
        iova: u64,
        /// Bytes between commands.
        step: u64,
        /// Commands.
        count: u64,
        /// `LEAF`.
        leaf: bool,
    },
}

impl Tlbi {
    /// Linux's choice of commands for `req`, with or without range
    /// invalidation (`ARM_SMMU_FEAT_RANGE_INV`).
    #[must_use]
    pub const fn plan(req: &Request, range_inv: bool) -> Self {
        let full = Self::All(Cmd::tlbi(CMDQ_OP_TLBI_NH_ASID, req.asid, 0));
        if req.size == 0 || req.leaf_size == 0 || req.iova.checked_add(req.size).is_none() {
            return full;
        }
        if range_inv {
            let first_tg = req.iova >> 12;
            let last_tg = (req.iova + req.size - 1) >> 12;
            let Some((first, trail)) = calc_range(first_tg, last_tg) else {
                return full;
            };
            let ttl = if req.leaf && req.uniform {
                ttl_for(req.leaf_size)
            } else {
                0
            };
            let a = Cmd::tlbi_va(
                CMDQ_OP_TLBI_NH_VA,
                req.asid,
                0,
                range_va(&first, req.leaf, ttl),
            );
            if trail.num == 0 {
                return Self::Ranges([a, a], 1);
            }
            let b = Cmd::tlbi_va(
                CMDQ_OP_TLBI_NH_VA,
                req.asid,
                0,
                range_va(&trail, req.leaf, ttl),
            );
            Self::Ranges([a, b], 2)
        } else {
            let count = req.size / req.leaf_size;
            if count == 0 || count > MAX_SINGLE_OPS {
                return full;
            }
            Self::Single {
                asid: req.asid,
                iova: req.iova,
                step: req.leaf_size,
                count,
                leaf: req.leaf,
            }
        }
    }

    /// How many commands.
    #[must_use]
    pub const fn len(&self) -> usize {
        match self {
            Self::All(_) => 1,
            Self::Ranges(_, n) => *n as usize,
            Self::Single { count, .. } => *count as usize,
        }
    }

    /// Is it empty? (Never: a plan always has a command.)
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The `i`th command (`i < len()`).
    #[must_use]
    pub const fn get(&self, i: usize) -> Cmd {
        match self {
            Self::All(c) => *c,
            Self::Ranges(c, _) => c[i],
            Self::Single {
                asid,
                iova,
                step,
                leaf,
                ..
            } => Cmd::tlbi_va(
                CMDQ_OP_TLBI_NH_VA,
                *asid,
                0,
                Va {
                    addr: *iova + i as u64 * *step,
                    leaf: *leaf,
                    ttl: 0,
                    tg: 0,
                    num: 0,
                    scale: 0,
                },
            ),
        }
    }

    /// The commands, in order.
    pub fn cmds(&self) -> impl ExactSizeIterator<Item = Cmd> + '_ {
        (0..self.len()).map(|i| self.get(i))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn linux_examples() {
        // One page: a plain NH_VA with the level-3 hint.
        let r = Request {
            asid: 1,
            iova: 0x5000,
            size: 0x1000,
            leaf_size: 0x1000,
            leaf: true,
            uniform: true,
        };
        let t = Tlbi::plan(&r, true);
        assert_eq!(t.len(), 1);
        let va = t.get(0).va();
        assert_eq!(
            (va.addr, va.num, va.scale, va.ttl, va.tg),
            (0x5000, 0, 0, 3, 1)
        );
        // 33 pages: 32 from the start at scale 0 ... rounded down to 16 at
        // scale 1, then one anchored at the end.
        let r = Request {
            size: 33 * 0x1000,
            ..r
        };
        let Tlbi::Ranges(c, 2) = Tlbi::plan(&r, true) else {
            panic!()
        };
        assert_eq!((c[0].va().num, c[0].va().scale), (15, 1));
        assert_eq!(
            (c[1].va().addr, c[1].va().num, c[1].va().scale),
            (0x5000 + 32 * 0x1000, 0, 0)
        );
        // Without RIL: one per page; too many and the ASID goes.
        assert_eq!(Tlbi::plan(&r, false).len(), 33);
        let big = Request {
            size: 513 * 0x1000,
            ..r
        };
        assert!(matches!(Tlbi::plan(&big, false), Tlbi::All(_)));
        assert_eq!(ttl_for(1 << 12), 3);
        assert_eq!(ttl_for(1 << 21), 2);
        assert_eq!(ttl_for(1 << 30), 1);
    }

    proptest! {
        /// The ranges cover exactly the requested granules: nothing
        /// missed, nothing outside, each command representable.
        #[test]
        fn ranges_cover_exactly(first in 0u64..(1 << 36), n in 1u64..(1 << 30)) {
            let last = first + n - 1;
            let (a, b) = calc_range(first, last).unwrap();
            for r in [a, b] {
                if r.num != 0 {
                    prop_assert!(r.num <= CMDQ_TLBI_RANGE_NUM_MAX + 1);
                    prop_assert!(r.scale <= 31);
                    prop_assert!(r.start_tg >= first);
                    prop_assert!(r.start_tg + r.span() - 1 <= last);
                }
            }
            prop_assert!(a.num >= 1);
            prop_assert_eq!(a.start_tg, first);
            // Union is contiguous and reaches the end.
            let end_a = a.start_tg + a.span();
            if b.num == 0 {
                prop_assert_eq!(end_a, last + 1);
            } else {
                prop_assert!(b.start_tg <= end_a);
                prop_assert_eq!(b.start_tg + b.span(), last + 1);
            }
        }
    }
}
