//! Context memory (the "backing store") for P5 and later firmware: how
//! much of each context type to give the firmware, how deep each page
//! table is, and the tables themselves in one caller-given arena.
//!
//! | Here | Linux |
//! |------|-------|
//! | [`Shape::of`] | `bnxt_alloc_ctx_pg_tbls()` (levels by page count), `bnxt_alloc_ctx_mem_blk()` |
//! | [`entries_for`] | `bnxt_setup_ctxm_pg_tbls()` (`roundup()`, `clamp_t()`) |
//! | [`plan`] | `bnxt_alloc_ctx_mem()` (the per-type counts, RoCE extras, enables) |
//! | [`CtxCaps::from_legacy`] | `bnxt_hwrm_func_backing_store_qcaps()` (TQM fast-path ring count) |
//! | [`write`](fn@write), [`pg_dir`] | `bnxt_alloc_ring()` for context pages (`BNXT_RMEM_VALID_PTE_FLAG`), `bnxt_init_ctx_mem()`, `bnxt_hwrm_set_pg_attr()` |
//!
//! Linux allocates every context page and table page separately with
//! `dma_alloc_coherent()`; here the caller gives one buffer
//! ([`Controller::set_context_memory`](crate::Controller::set_context_memory),
//! 4 KiB aligned) and the driver carves it into 4 KiB pages in a fixed
//! order: for each planned type in `hsi.h` type order, for each instance,
//! the top table (when there is one), the second-level tables, then the
//! data pages. The firmware sees only bus addresses, so the arena may be
//! scattered in bus space as long as [`DmaBuffer::bus_addr_at`] says where
//! each page is.

use hw::DmaBuffer;

use crate::error::Invalid;
use crate::ring::{PAGE, PTE_VALID};
use crate::wire::bs::{
    BsCaps, CtxCaps, INIT_WHOLE, MAX_TQM_FP_RINGS, PgDir, cfg_enables, ctx_type, pg_attr,
};

/// `MAX_CTX_PAGES`: entries of one 4 KiB page table.
pub const MAX_CTX_PAGES: u32 = (PAGE / 8) as u32;
/// `MAX_CTX_TOTAL_PAGES`: the most a two-level table reaches.
pub const MAX_CTX_TOTAL_PAGES: u32 = MAX_CTX_PAGES * MAX_CTX_PAGES;
/// `BNXT_MAX_QUEUE`.
pub const MAX_QUEUE: u8 = 8;

/// The context types this driver configures, in `hsi.h` type order (the
/// order CFG_V2 is sent and the arena laid out).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum CtxKind {
    /// `BNXT_CTX_QP`.
    Qp = 0,
    /// `BNXT_CTX_SRQ`.
    Srq,
    /// `BNXT_CTX_CQ`.
    Cq,
    /// `BNXT_CTX_VNIC`.
    Vnic,
    /// `BNXT_CTX_STAT`.
    Stat,
    /// `BNXT_CTX_STQM`: the slow-path TQM ring.
    Stqm,
    /// `BNXT_CTX_FTQM`: the fast-path TQM rings, one instance each.
    Ftqm,
    /// `BNXT_CTX_MRAV` (RoCE).
    Mrav,
    /// `BNXT_CTX_TIM` (RoCE).
    Tim,
}

/// How many [`CtxKind`]s.
pub const KINDS: usize = 9;

impl CtxKind {
    /// Every kind, in order.
    pub const ALL: [Self; KINDS] = [
        Self::Qp,
        Self::Srq,
        Self::Cq,
        Self::Vnic,
        Self::Stat,
        Self::Stqm,
        Self::Ftqm,
        Self::Mrav,
        Self::Tim,
    ];

    /// The `hsi.h` type number.
    #[must_use]
    pub const fn hsi_type(self) -> u16 {
        match self {
            Self::Qp => ctx_type::QP,
            Self::Srq => ctx_type::SRQ,
            Self::Cq => ctx_type::CQ,
            Self::Vnic => ctx_type::VNIC,
            Self::Stat => ctx_type::STAT,
            Self::Stqm => ctx_type::STQM,
            Self::Ftqm => ctx_type::FTQM,
            Self::Mrav => ctx_type::MRAV,
            Self::Tim => ctx_type::TIM,
        }
    }

    /// The kind of an `hsi.h` type number this driver configures.
    #[must_use]
    pub const fn of_type(t: u16) -> Option<Self> {
        Some(match t {
            ctx_type::QP => Self::Qp,
            ctx_type::SRQ => Self::Srq,
            ctx_type::CQ => Self::Cq,
            ctx_type::VNIC => Self::Vnic,
            ctx_type::STAT => Self::Stat,
            ctx_type::STQM => Self::Stqm,
            ctx_type::FTQM => Self::Ftqm,
            ctx_type::MRAV => Self::Mrav,
            ctx_type::TIM => Self::Tim,
            _ => return None,
        })
    }
}

/// Every type's capabilities, indexed by [`CtxKind`].
pub type CapsTable = [CtxCaps; KINDS];

impl CtxCaps {
    /// The table the legacy QCAPS gives (`bnxt_hwrm_func_backing_store_qcaps()`):
    /// the fast-path TQM rings are `tqm_fp_rings_count` instances of the
    /// TQM shape, one per CoS queue (`bp->max_q`) when it is zero, at most
    /// `BNXT_MAX_TQM_FP_RINGS`.
    #[must_use]
    pub const fn from_legacy(c: &BsCaps, max_q: u8) -> CapsTable {
        let mut fp = c.tqm_fp_rings;
        if fp == 0 {
            fp = if max_q > MAX_QUEUE { MAX_QUEUE } else { max_q };
        } else if fp > MAX_TQM_FP_RINGS {
            fp = MAX_TQM_FP_RINGS;
        }
        let mut ftqm = c.tqm;
        ftqm.instance_bmap = (1u32 << fp) - 1;
        [
            c.qp, c.srq, c.cq, c.vnic, c.stat, c.tqm, ftqm, c.mrav, c.tim,
        ]
    }
}

/// One table's page-table shape (`bnxt_alloc_ctx_pg_tbls()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Shape {
    /// `rmem->depth`: 0 (the page itself), 1 (one table) or 2 (a table of
    /// tables).
    pub depth: u8,
    /// Data pages (`ctx_pg->nr_pages`).
    pub data_pages: u32,
    /// Second-level tables (depth 2 only).
    pub tables: u32,
}

impl Shape {
    /// `bnxt_alloc_ctx_pg_tbls(mem_size, depth)`: `None` for nothing to
    /// back or more than `MAX_CTX_TOTAL_PAGES` (Linux `-EINVAL`). More
    /// than one table's worth of pages, or a requested depth above one,
    /// takes two levels; otherwise one level whenever there is more than
    /// a page or any depth was asked for.
    #[must_use]
    pub const fn of(mem_size: u64, depth: u8) -> Option<Self> {
        if mem_size == 0 {
            return None;
        }
        let n = mem_size.div_ceil(PAGE as u64);
        if n > MAX_CTX_TOTAL_PAGES as u64 {
            return None;
        }
        let n = n as u32;
        if n > MAX_CTX_PAGES || depth > 1 {
            Some(Self {
                depth: 2,
                data_pages: n,
                tables: n.div_ceil(MAX_CTX_PAGES),
            })
        } else {
            Some(Self {
                depth: if n > 1 || depth > 0 { 1 } else { 0 },
                data_pages: n,
                tables: 0,
            })
        }
    }

    /// Pages this shape takes from the arena: the top table (depth ≥ 1),
    /// the second-level tables and the data.
    #[must_use]
    pub const fn pages(&self) -> u32 {
        let top = if self.depth >= 1 { 1 } else { 0 };
        top + self.tables + self.data_pages
    }

    /// Valid entries of the top table: the data pages at depth 1, the
    /// second-level tables at depth 2.
    #[must_use]
    pub const fn top_entries(&self) -> u32 {
        match self.depth {
            0 => 0,
            1 => self.data_pages,
            _ => self.tables,
        }
    }
}

/// `bnxt_setup_ctxm_pg_tbls()`'s count: `want` rounded up to the
/// type's multiple, then clamped to `[min, max]` (`clamp_t()`: the
/// maximum wins over the minimum).
#[must_use]
pub const fn entries_for(c: &CtxCaps, want: u32) -> u32 {
    let mut e = want as u64;
    if c.entry_multiple != 0 {
        let m = c.entry_multiple as u64;
        e = e.div_ceil(m) * m;
    }
    if e < c.min_entries as u64 {
        e = c.min_entries as u64;
    }
    if e > c.max_entries as u64 {
        e = c.max_entries as u64;
    }
    e as u32
}

/// One type as planned.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Planned {
    /// Configured at all.
    pub used: bool,
    /// The capabilities (MR/AV's split entries as Linux adjusts them).
    pub caps: CtxCaps,
    /// Entries per instance (`ctx_pg->entries`).
    pub entries: u32,
    /// Each instance's table.
    pub shape: Shape,
}

impl Planned {
    /// Arena pages over every instance.
    #[must_use]
    pub const fn pages(&self) -> u64 {
        if !self.used {
            return 0;
        }
        self.shape.pages() as u64 * self.caps.instances() as u64
    }
}

/// What [`plan`] decided: every type's count and shape, and the legacy
/// CFG's enables and flags.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CtxPlan {
    /// Indexed by [`CtxKind`].
    pub kinds: [Planned; KINDS],
    /// FUNC_BACKING_STORE_CFG `enables`.
    pub enables: u32,
    /// The arena pages it takes.
    pub pages: u64,
}

impl CtxPlan {
    /// The planned type.
    #[must_use]
    pub const fn get(&self, k: CtxKind) -> &Planned {
        &self.kinds[k as usize]
    }

    /// Bytes of arena it takes.
    #[must_use]
    pub const fn bytes(&self) -> u64 {
        self.pages * PAGE as u64
    }

    /// The first arena page of instance `inst` of `k`.
    #[must_use]
    pub const fn first_page(&self, k: CtxKind, inst: u32) -> u64 {
        let mut p = 0u64;
        let mut i = 0;
        while i < k as usize {
            p += self.kinds[i].pages();
            i += 1;
        }
        p + inst as u64 * self.kinds[k as usize].shape.pages() as u64
    }
}

/// What made a plan impossible: the type whose capabilities Linux's
/// `bnxt_setup_ctxm_pg_tbls()` rejects (no entry size, nothing to back,
/// more than a two-level table reaches).
pub type BadType = u16;

/// Linux's knobs for [`plan`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PlanInput {
    /// The firmware offers RoCE (`BNXT_FLAG_ROCE_CAP`) and RoCE contexts
    /// are wanted (Linux: not a kdump kernel).
    pub rdma: bool,
    /// `BNXT_FW_CAP_SW_MAX_RESOURCE_LIMITS`: give RoCE everything.
    pub sw_res_lmt: bool,
}

/// `bnxt_alloc_ctx_mem()`'s sizing on P5 and later: L2 QPs and QP1s,
/// the L2 SRQs and CQs, every VNIC and statistics context, the slow-path
/// TQM ring for all of those, a fast-path TQM ring per instance; with
/// RoCE, extra QPs/SRQs (two-level tables), MR/AV and timers.
pub fn plan(t: &CapsTable, inp: PlanInput) -> Result<CtxPlan, BadType> {
    let qp = &t[CtxKind::Qp as usize];
    let srq = &t[CtxKind::Srq as usize];
    let (l2_qps, qp1_qps, fast_qpmd) = (qp.split[0], qp.split[1], qp.split[2]);
    let srqs = srq.split[0];
    let mut pg_lvl = 1;
    let mut extra_qps = 0u32;
    let mut extra_srqs = 0u32;
    let mut ena = 0u32;
    if inp.rdma {
        pg_lvl = 2;
        let spare = qp
            .max_entries
            .saturating_sub(l2_qps)
            .saturating_sub(qp1_qps);
        let spare_srqs = srq.max_entries.saturating_sub(srqs);
        if inp.sw_res_lmt {
            extra_qps = spare;
            extra_srqs = spare_srqs;
        } else {
            // "allocate extra qps if fw supports RoCE fast qp destroy feature"
            extra_qps = spare.min(65536).saturating_add(fast_qpmd);
            extra_srqs = spare_srqs.min(8192);
        }
        if fast_qpmd != 0 {
            ena |= cfg_enables::QP_FAST_QPMD;
        }
    }
    let mut p = CtxPlan::default();
    let mut set = |k: CtxKind, caps: CtxCaps, want: u32, lvl: u8| -> Result<(), BadType> {
        if caps.entry_size == 0 {
            return Err(k.hsi_type());
        }
        let entries = entries_for(&caps, want);
        let mem = entries as u64 * caps.entry_size as u64;
        let shape = Shape::of(mem, lvl).ok_or(k.hsi_type())?;
        p.kinds[k as usize] = Planned {
            used: true,
            caps,
            entries,
            shape,
        };
        Ok(())
    };
    let qps = l2_qps.saturating_add(qp1_qps).saturating_add(extra_qps);
    set(CtxKind::Qp, *qp, qps, pg_lvl)?;
    set(CtxKind::Srq, *srq, srqs.saturating_add(extra_srqs), pg_lvl)?;
    let cq = &t[CtxKind::Cq as usize];
    set(
        CtxKind::Cq,
        *cq,
        cq.split[0].saturating_add(extra_qps.saturating_mul(2)),
        pg_lvl,
    )?;
    let vnic = &t[CtxKind::Vnic as usize];
    set(CtxKind::Vnic, *vnic, vnic.max_entries, 1)?;
    let stat = &t[CtxKind::Stat as usize];
    set(CtxKind::Stat, *stat, stat.max_entries, 1)?;
    if inp.rdma {
        let mut mrav = t[CtxKind::Mrav as usize];
        let (num_mr, num_ah);
        if inp.sw_res_lmt && mrav.split_cnt == 1 {
            num_ah = mrav.split[0];
            num_mr = mrav.max_entries.saturating_sub(num_ah);
        } else {
            // "128K extra is needed to accommodate static AH context
            // allocation by f/w."
            num_mr = (mrav.max_entries / 2).min(1024 * 256);
            num_ah = num_mr.min(1024 * 128);
            mrav.split_cnt = 1;
            if mrav.split[0] == 0 || mrav.split[0] > num_ah {
                mrav.split[0] = num_ah;
            }
        }
        set(CtxKind::Mrav, mrav, num_mr.saturating_add(num_ah), 2)?;
        ena |= cfg_enables::MRAV;
        set(CtxKind::Tim, t[CtxKind::Tim as usize], qps, 1)?;
        ena |= cfg_enables::TIM;
    }
    let qp_tqm = l2_qps.saturating_add(extra_qps.saturating_add(qp1_qps).saturating_mul(2));
    let stqm = &t[CtxKind::Stqm as usize];
    set(
        CtxKind::Stqm,
        *stqm,
        vnic.split[0]
            .saturating_add(qp_tqm)
            .saturating_add(stqm.min_entries),
        2,
    )?;
    let ftqm = t[CtxKind::Ftqm as usize];
    set(CtxKind::Ftqm, ftqm, qp_tqm, 2)?;
    // TQM_SP and one enable per fast-path ring (legacy CFG has eight).
    let fp = ftqm.instances().min(MAX_TQM_FP_RINGS as u32);
    let mut i = 0;
    while i <= fp {
        ena |= cfg_enables::TQM_SP << i;
        i += 1;
    }
    p.enables = ena | cfg_enables::DFLT;
    let mut pages = 0u64;
    for k in &p.kinds {
        pages += k.pages();
    }
    p.pages = pages;
    Ok(p)
}

/// The page table entry for a context page (`BNXT_RMEM_VALID_PTE_FLAG`:
/// valid, never the ring `LAST` bits).
#[must_use]
pub const fn ctx_pte(addr: u64) -> u64 {
    addr | PTE_VALID
}

/// Lay every planned table out in `arena`: zero the pages (Linux's
/// `dma_alloc_coherent()` returns zeroed memory), write every page-table
/// entry, write the firmware's initial value into every entry
/// (`bnxt_init_ctx_mem()`, only within each page), then
/// `sync_for_device` the whole span. `BufferTooSmall` when the arena is
/// shorter than [`CtxPlan::bytes`].
pub fn write<D: DmaBuffer>(arena: &mut D, p: &CtxPlan) -> Result<(), Invalid> {
    let need = p.bytes();
    if need > arena.len() as u64 {
        return Err(Invalid::BufferTooSmall {
            need: usize::try_from(need).unwrap_or(usize::MAX),
            have: arena.len(),
        });
    }
    let need = need as usize;
    arena.zero(0, need);
    for k in CtxKind::ALL {
        let pl = p.get(k);
        if !pl.used {
            continue;
        }
        for inst in 0..pl.caps.instances() {
            let base = p.first_page(k, inst) as usize;
            write_one(arena, base, &pl.shape, &pl.caps);
        }
    }
    arena.sync_for_device(0, need);
    Ok(())
}

fn page_addr<D: DmaBuffer>(arena: &D, page: usize) -> u64 {
    arena.bus_addr_at(page * PAGE).0
}

fn write_one<D: DmaBuffer>(arena: &mut D, base: usize, s: &Shape, c: &CtxCaps) {
    let data = base + (s.pages() - s.data_pages) as usize;
    match s.depth {
        0 => {}
        1 => {
            for i in 0..s.data_pages as usize {
                let e = ctx_pte(page_addr(arena, data + i));
                arena.write_u64_le(base * PAGE + 8 * i, e);
            }
        }
        _ => {
            for t in 0..s.tables as usize {
                let tbl = base + 1 + t;
                let e = ctx_pte(page_addr(arena, tbl));
                arena.write_u64_le(base * PAGE + 8 * t, e);
                let first = t * MAX_CTX_PAGES as usize;
                let last = (first + MAX_CTX_PAGES as usize).min(s.data_pages as usize);
                for i in first..last {
                    let e = ctx_pte(page_addr(arena, data + i));
                    arena.write_u64_le(tbl * PAGE + 8 * (i - first), e);
                }
            }
        }
    }
    if c.init_value != 0 {
        for i in 0..s.data_pages as usize {
            init_page(arena, (data + i) * PAGE, c);
        }
    }
}

/// `bnxt_init_ctx_mem()`: the initial value at `init_offset` of every
/// entry that starts in the page (bytes past the page are left alone), or
/// the whole page.
fn init_page<D: DmaBuffer>(arena: &mut D, off: usize, c: &CtxCaps) {
    if c.init_offset == INIT_WHOLE {
        let chunk = [c.init_value; 64];
        for o in (0..PAGE).step_by(64) {
            arena.write_bytes(off + o, &chunk);
        }
        return;
    }
    let step = usize::from(c.entry_size.max(1));
    let at = usize::from(c.init_offset);
    let mut i = 0;
    while i + at < PAGE {
        arena.write_u8(off + i + at, c.init_value);
        i += step;
    }
}

/// Where instance `inst` of `k`'s table is, for CFG
/// (`bnxt_hwrm_set_pg_attr()`): the top table at depth 1 or 2, the only
/// page at depth 0.
#[must_use]
pub fn pg_dir<D: DmaBuffer>(arena: &D, p: &CtxPlan, k: CtxKind, inst: u32) -> PgDir {
    let pl = p.get(k);
    if !pl.used {
        return PgDir::default();
    }
    let base = p.first_page(k, inst) as usize;
    PgDir {
        attr: pg_attr(pl.shape.depth),
        dir: page_addr(arena, base),
        entries: pl.entries,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;

    fn caps(es: u16, min: u32, max: u32) -> CtxCaps {
        CtxCaps {
            valid: true,
            entry_size: es,
            min_entries: min,
            max_entries: max,
            init_offset: INIT_WHOLE,
            ..CtxCaps::default()
        }
    }

    fn table() -> CapsTable {
        let mut t = [CtxCaps::default(); KINDS];
        t[0] = CtxCaps {
            split: [16, 2, 0, 0],
            ..caps(0x200, 0, 128)
        };
        t[1] = CtxCaps {
            split: [16, 0, 0, 0],
            ..caps(0x40, 0, 64)
        };
        t[2] = CtxCaps {
            split: [32, 0, 0, 0],
            ..caps(0x40, 0, 128)
        };
        t[3] = CtxCaps {
            split: [8, 0, 0, 0],
            ..caps(0x100, 0, 16)
        };
        t[4] = caps(0x100, 0, 32);
        let tqm = CtxCaps {
            entry_multiple: 8,
            ..caps(16, 32, 1024)
        };
        t[5] = tqm;
        t[6] = CtxCaps {
            instance_bmap: 0xf,
            ..tqm
        };
        t[7] = CtxCaps {
            split: [0, 0, 0, 0],
            ..caps(0x40, 0, 256)
        };
        t[8] = caps(16, 0, 64);
        t
    }

    #[test]
    fn levels_follow_bnxt_alloc_ctx_pg_tbls() {
        assert_eq!(Shape::of(0, 1), None);
        let s = Shape::of(100, 0).unwrap();
        assert_eq!((s.depth, s.data_pages, s.pages()), (0, 1, 1));
        let s = Shape::of(100, 1).unwrap();
        assert_eq!((s.depth, s.data_pages, s.pages()), (1, 1, 2));
        let s = Shape::of(3 * 4096, 0).unwrap();
        assert_eq!((s.depth, s.pages()), (1, 4));
        let s = Shape::of(512 * 4096, 1).unwrap();
        assert_eq!((s.depth, s.tables), (1, 0));
        let s = Shape::of(513 * 4096, 1).unwrap();
        assert_eq!((s.depth, s.tables, s.pages()), (2, 2, 1 + 2 + 513));
        let s = Shape::of(10, 2).unwrap();
        assert_eq!((s.depth, s.tables, s.pages()), (2, 1, 3));
        assert!(Shape::of(u64::from(MAX_CTX_TOTAL_PAGES) * 4096, 2).is_some());
        assert!(Shape::of(u64::from(MAX_CTX_TOTAL_PAGES) * 4096 + 1, 2).is_none());
    }

    #[test]
    fn entries_round_then_clamp() {
        let c = CtxCaps {
            entry_multiple: 8,
            ..caps(16, 32, 100)
        };
        assert_eq!(entries_for(&c, 0), 32);
        assert_eq!(entries_for(&c, 33), 40);
        assert_eq!(entries_for(&c, 99), 100);
        assert_eq!(entries_for(&c, u32::MAX), 100);
    }

    #[test]
    fn plan_follows_bnxt_alloc_ctx_mem_without_roce() {
        let p = plan(
            &table(),
            PlanInput {
                rdma: false,
                sw_res_lmt: false,
            },
        )
        .unwrap();
        assert_eq!(p.get(CtxKind::Qp).entries, 18);
        assert_eq!(p.get(CtxKind::Qp).shape.depth, 1);
        assert_eq!(p.get(CtxKind::Srq).entries, 16);
        assert_eq!(p.get(CtxKind::Cq).entries, 32);
        assert_eq!(p.get(CtxKind::Vnic).entries, 16);
        assert_eq!(p.get(CtxKind::Stat).entries, 32);
        // 8 VNICs + 16 L2 QPs + 2 * 2 QP1 + min 32 = 60, rounded to 64.
        assert_eq!(p.get(CtxKind::Stqm).entries, 64);
        assert_eq!(p.get(CtxKind::Stqm).shape.depth, 2);
        // 16 + 4 = 20 → 24, clamped up to 32.
        assert_eq!(p.get(CtxKind::Ftqm).entries, 32);
        assert!(!p.get(CtxKind::Mrav).used && !p.get(CtxKind::Tim).used);
        assert_eq!(p.enables, cfg_enables::DFLT | (0x1f << 5));
        // QP 1+3, SRQ 2, CQ 2, VNIC 2, STAT 3, STQM 3, FTQM 4*3.
        assert_eq!(p.pages, 4 + 2 + 2 + 2 + 3 + 3 + 12);
        assert_eq!(p.first_page(CtxKind::Srq, 0), 4);
        assert_eq!(p.first_page(CtxKind::Ftqm, 2), 4 + 2 + 2 + 2 + 3 + 3 + 6);
    }

    #[test]
    fn plan_with_roce_adds_extras_and_two_levels() {
        let p = plan(
            &table(),
            PlanInput {
                rdma: true,
                sw_res_lmt: false,
            },
        )
        .unwrap();
        // 128 - 16 - 2 = 110 extra QPs.
        assert_eq!(p.get(CtxKind::Qp).entries, 128);
        assert_eq!(p.get(CtxKind::Qp).shape.depth, 2);
        assert_eq!(p.get(CtxKind::Srq).entries, 64);
        assert_eq!(p.get(CtxKind::Cq).entries, 128);
        let m = p.get(CtxKind::Mrav);
        // num_mr = 128, num_ah = 128.
        assert_eq!(
            (m.entries, m.caps.split_cnt, m.caps.split[0]),
            (256, 1, 128)
        );
        assert_eq!(p.get(CtxKind::Tim).entries, 64);
        assert!(p.enables & (cfg_enables::MRAV | cfg_enables::TIM) != 0);
    }

    #[test]
    fn a_type_without_an_entry_size_is_refused() {
        let mut t = table();
        t[2].entry_size = 0;
        let r = plan(
            &t,
            PlanInput {
                rdma: false,
                sw_res_lmt: false,
            },
        );
        assert_eq!(r, Err(ctx_type::CQ));
    }

    #[test]
    fn tables_point_at_their_pages() {
        let mut t = table();
        t[0].init_value = 0xa5;
        t[0].init_offset = 4;
        let p = plan(
            &t,
            PlanInput {
                rdma: false,
                sw_res_lmt: false,
            },
        )
        .unwrap();
        let mut a = HostDma::new(vec![0xeeu8; p.bytes() as usize], BusAddr(0x40_0000));
        write(&mut a, &p).unwrap();
        let qp = pg_dir(&a, &p, CtxKind::Qp, 0);
        assert_eq!((qp.attr, qp.dir, qp.entries), (1, 0x40_0000, 18));
        for i in 0..3u64 {
            assert_eq!(
                a.read_u64_le(8 * i as usize),
                (0x40_1000 + 0x1000 * i) | PTE_VALID
            );
        }
        assert_eq!(a.read_u64_le(24), 0);
        assert_eq!(a.read_u8(0x1000 + 4), 0xa5);
        assert_eq!(a.read_u8(0x1000 + 0x200 + 4), 0xa5);
        assert_eq!(a.read_u8(0x1000 + 5), 0);
        // STQM: top table → one second-level table → one data page.
        let s = pg_dir(&a, &p, CtxKind::Stqm, 0);
        let base = p.first_page(CtxKind::Stqm, 0) as usize * 4096;
        assert_eq!(s.attr, 2);
        assert_eq!(a.read_u64_le(base), (0x40_0000 + base as u64 + 0x1000) | 1);
        assert_eq!(
            a.read_u64_le(base + 0x1000),
            (0x40_0000 + base as u64 + 0x2000) | 1
        );
        let mut small = HostDma::new(vec![0u8; 4096], BusAddr(0x40_0000));
        assert!(matches!(
            write(&mut small, &p),
            Err(Invalid::BufferTooSmall { .. })
        ));
    }
}
