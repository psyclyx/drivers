//! The stream table in caller memory: linear or two-level, and updating
//! one entry while the SMMU may be reading it (IHI 0070 §3.3 "Data
//! structures and translation procedure", §5.2; Linux
//! `arm_smmu_init_strtab_linear()`, `arm_smmu_init_strtab_2lvl()`,
//! `arm_smmu_init_l2_strtab()`, `arm_smmu_init_initial_stes()`,
//! `arm_smmu_write_strtab()`, `arm_smmu_write_ste()`,
//! `arm_smmu_get_step_for_sid()`).
//!
//! The caller owns every byte: the linear table (or the level-1 table)
//! when the table is made, and each level-2 table (256 STEs, one PCI bus)
//! as it hands it over with [`StreamTable::add_l2`]. `L2` is how many
//! level-2 tables the value can hold.

use hw::{Barrier, DmaBuffer, Fence, Hal, Mmio, ignore};

use crate::caps::{Caps, Features};
use crate::error::{Invalid, Result, Unsupported, Wait};
use crate::queue::CmdQueue;
use crate::quirks::Options;
use crate::regs::{
    STRTAB_BASE_ADDR_MASK, STRTAB_BASE_CFG_FMT_2LVL, STRTAB_BASE_CFG_FMT_LINEAR, STRTAB_BASE_RA,
    StrtabBaseCfg,
};
use crate::wire::entry::{Image, Plan, changed, plan};
use crate::wire::ste::{
    STE_SHIFT, STE_SIZE, STRTAB_MAX_L1_ENTRIES, STRTAB_NUM_L2_STES, STRTAB_SPLIT, l1_desc, l1_idx,
    l2_idx,
};
use crate::wire::{Cmd, ENTRY_QWORDS, Ste};

/// Bytes of one level-2 table (`sizeof(struct arm_smmu_strtab_l2)`).
pub const L2_TABLE_SIZE: usize = (STRTAB_NUM_L2_STES as usize) << STE_SHIFT;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Format {
    Linear { log2size: u8 },
    TwoLevel { log2size: u8, l1_entries: u32 },
}

/// The stream table.
#[derive(Debug)]
pub struct StreamTable<D, const L2: usize = 0> {
    base: D,
    fmt: Format,
    l2: [Option<(u32, D)>; L2],
    prefetch: bool,
}

/// `size` rounded up to the 64-byte floor the base registers allow.
const fn table_align(size: usize) -> u64 {
    if size < 64 { 64 } else { size as u64 }
}

fn check_buf<D: DmaBuffer>(buf: &D, need: usize, align: u64) -> Result<()> {
    if buf.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: buf.len(),
        }
        .into());
    }
    if !buf.bus_addr().is_aligned(align) {
        return Err(Invalid::BufferMisaligned { align }.into());
    }
    Ok(())
}

/// Store `ste` into `buf` at `off` and make it visible (no ordering
/// against the SMMU: for tables it is not reading yet).
fn fill<D: DmaBuffer>(buf: &mut D, off: usize, n: usize, ste: &Ste) {
    let bytes = ste.to_bytes();
    for i in 0..n {
        buf.write_bytes(off + i * STE_SIZE, &bytes);
    }
    buf.sync_for_device(off, n * STE_SIZE);
}

impl<D: DmaBuffer, const L2: usize> StreamTable<D, L2> {
    /// `arm_smmu_init_strtab_linear()`: a linear table of `2^log2size`
    /// STEs over `buf` (aligned to its size), every entry `initial` (Linux
    /// uses [`Ste::abort`]). `log2size` may be below `IDR1.SIDSIZE`; a
    /// StreamID past it is `C_BAD_STREAMID`.
    pub fn linear(mut buf: D, caps: &Caps, log2size: u8, initial: &Ste) -> Result<Self> {
        let log2size = log2size.min(caps.sid_bits);
        let n = 1usize << log2size;
        check_buf(&buf, n * STE_SIZE, table_align(n * STE_SIZE))?;
        fill(&mut buf, 0, n, initial);
        Ok(Self {
            base: buf,
            fmt: Format::Linear { log2size },
            l2: core::array::from_fn(|_| None),
            prefetch: !caps.options.contains(Options::SKIP_PREFETCH),
        })
    }

    /// `arm_smmu_init_strtab_2lvl()`: a two-level table covering
    /// `2^log2size` StreamIDs (at most `IDR1.SIDSIZE`, and Linux's
    /// `STRTAB_MAX_L1_ENTRIES` level-1 entries) with every level-1
    /// descriptor invalid. Level-2 tables come with [`add_l2`](Self::add_l2).
    pub fn two_level(mut l1: D, caps: &Caps, log2size: u8) -> Result<Self> {
        if !caps.features.contains(Features::TWO_LVL_STRTAB) {
            return Err(Unsupported::NoTwoLevel.into());
        }
        let log2size = log2size.min(caps.sid_bits).max(STRTAB_SPLIT);
        let l1_entries = (1u32 << (log2size - STRTAB_SPLIT)).min(STRTAB_MAX_L1_ENTRIES);
        let size = l1_entries as usize * 8;
        check_buf(&l1, size, table_align(size))?;
        l1.zero(0, size);
        l1.sync_for_device(0, size);
        Ok(Self {
            base: l1,
            fmt: Format::TwoLevel {
                log2size: STRTAB_SPLIT + l1_entries.trailing_zeros() as u8,
                l1_entries,
            },
            l2: core::array::from_fn(|_| None),
            prefetch: !caps.options.contains(Options::SKIP_PREFETCH),
        })
    }

    /// StreamID bits the table covers (`STRTAB_BASE_CFG.LOG2SIZE`).
    #[must_use]
    pub const fn log2size(&self) -> u8 {
        match self.fmt {
            Format::Linear { log2size } | Format::TwoLevel { log2size, .. } => log2size,
        }
    }

    /// Is this a two-level table?
    #[must_use]
    pub const fn is_two_level(&self) -> bool {
        matches!(self.fmt, Format::TwoLevel { .. })
    }

    /// `STRTAB_BASE` (`arm_smmu_write_strtab()`).
    #[must_use]
    pub fn base_reg(&self) -> u64 {
        (self.base.bus_addr().0 & STRTAB_BASE_ADDR_MASK) | STRTAB_BASE_RA
    }

    /// `STRTAB_BASE_CFG` (`arm_smmu_write_strtab()`).
    #[must_use]
    pub fn base_cfg(&self) -> StrtabBaseCfg {
        match self.fmt {
            Format::Linear { log2size } => StrtabBaseCfg(0)
                .with(StrtabBaseCfg::FMT, STRTAB_BASE_CFG_FMT_LINEAR)
                .with(StrtabBaseCfg::LOG2SIZE, u32::from(log2size)),
            Format::TwoLevel { log2size, .. } => StrtabBaseCfg(0)
                .with(StrtabBaseCfg::FMT, STRTAB_BASE_CFG_FMT_2LVL)
                .with(StrtabBaseCfg::LOG2SIZE, u32::from(log2size))
                .with(StrtabBaseCfg::SPLIT, u32::from(STRTAB_SPLIT)),
        }
    }

    /// `arm_smmu_init_l2_strtab()`: install `buf` (16 KiB, aligned to its
    /// size) as the level-2 table for StreamIDs `l1 * 256 ..`, every entry
    /// `initial`. The STEs are published (fenced) before the level-1
    /// descriptor that points at them, which is one 64-bit store.
    pub fn add_l2<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        l1: u32,
        mut buf: D,
        initial: &Ste,
    ) -> Result<()> {
        let Format::TwoLevel { l1_entries, .. } = self.fmt else {
            return Err(Unsupported::NoTwoLevel.into());
        };
        if l1 >= l1_entries {
            return Err(Invalid::StreamId {
                sid: l1 * STRTAB_NUM_L2_STES,
            }
            .into());
        }
        if self.l2_slot(l1).is_some() {
            return Err(Invalid::L2Exists { l1 }.into());
        }
        let Some(slot) = self.l2.iter().position(Option::is_none) else {
            return Err(Invalid::L2SlotsFull.into());
        };
        check_buf(&buf, L2_TABLE_SIZE, L2_TABLE_SIZE as u64)?;
        fill(&mut buf, 0, STRTAB_NUM_L2_STES as usize, initial);
        // "Ensure the new L2 table is fully visible."
        b.fence(Fence::DmaWrite);
        let off = l1 as usize * 8;
        self.base.write_u64_le(off, l1_desc(buf.bus_addr().0));
        self.base.sync_for_device(off, 8);
        self.l2[slot] = Some((l1, buf));
        Ok(())
    }

    /// Has the level-2 table for level-1 index `l1` been installed?
    #[must_use]
    pub fn has_l2(&self, l1: u32) -> bool {
        self.l2_slot(l1).is_some()
    }

    fn l2_slot(&self, l1: u32) -> Option<usize> {
        self.l2
            .iter()
            .position(|s| matches!(s, Some((i, _)) if *i == l1))
    }

    /// `arm_smmu_get_step_for_sid()`: the buffer and offset of `sid`'s STE.
    fn locate(&self, sid: u32) -> Result<(Option<usize>, usize)> {
        match self.fmt {
            Format::Linear { log2size } => {
                if u64::from(sid) >> log2size != 0 {
                    return Err(Invalid::StreamId { sid }.into());
                }
                Ok((None, (sid as usize) << STE_SHIFT))
            }
            Format::TwoLevel { log2size, .. } => {
                if u64::from(sid) >> log2size != 0 {
                    return Err(Invalid::StreamId { sid }.into());
                }
                let slot = self
                    .l2_slot(l1_idx(sid))
                    .ok_or(Invalid::NoL2Table { sid })?;
                Ok((Some(slot), (l2_idx(sid) as usize) << STE_SHIFT))
            }
        }
    }

    fn buf_mut(&mut self, slot: Option<usize>) -> &mut D {
        match slot {
            None => &mut self.base,
            Some(s) => &mut self.l2[s].as_mut().expect("located slot").1,
        }
    }

    fn buf(&self, slot: Option<usize>) -> &D {
        match slot {
            None => &self.base,
            Some(s) => &self.l2[s].as_ref().expect("located slot").1,
        }
    }

    /// The STE in memory for `sid`.
    pub fn ste(&self, sid: u32) -> Result<Ste> {
        let (slot, off) = self.locate(sid)?;
        let buf = self.buf(slot);
        buf.sync_for_cpu(off, STE_SIZE);
        let mut b = [0u8; STE_SIZE];
        buf.read_bytes(off, &mut b);
        Ok(Ste::from_bytes(&b))
    }

    /// Store `ste` for `sid` with no sequencing and no invalidation: only
    /// for a table the SMMU is not using yet (before
    /// [`Controller::enable`](crate::Controller::enable), as
    /// `arm_smmu_init_initial_stes()` does; afterwards use
    /// [`write_ste`](Self::write_ste)).
    pub fn preset(&mut self, sid: u32, ste: &Ste) -> Result<()> {
        let (slot, off) = self.locate(sid)?;
        fill(self.buf_mut(slot), off, 1, ste);
        Ok(())
    }

    /// The plan [`write_ste`](Self::write_ste) follows for `sid`.
    pub fn plan_ste(&self, sid: u32, target: &Ste) -> Result<Plan> {
        let cur = self.ste(sid)?;
        Ok(plan(
            &cur.0,
            &target.0,
            &cur.used(),
            &target.used(),
            &Ste::update_safe(&cur, target),
        ))
    }

    /// Store one step of a plan: only the qwords that change, each one
    /// 64-bit store, then `sync_for_device`. The caller then issues
    /// `CFGI_STE(sid, leaf)` and a `CMD_SYNC` before the next step.
    pub fn store_step(&mut self, sid: u32, step: &Image) -> Result<()> {
        let (slot, off) = self.locate(sid)?;
        let cur = self.ste(sid)?;
        let buf = self.buf_mut(slot);
        store_qwords(buf, off, &cur.0, step);
        Ok(())
    }

    /// `arm_smmu_write_ste()`: move `sid`'s STE to `target` without the
    /// SMMU ever seeing a torn entry, invalidating its cached copy after
    /// each step (`CFGI_STE` + `CMD_SYNC`), then prefetch the new
    /// configuration unless the SMMU is known to mishandle that.
    pub async fn write_ste<H, M, D2>(
        &mut self,
        hal: &H,
        cmdq: &mut CmdQueue<M, D2>,
        sid: u32,
        target: &Ste,
    ) -> Result<()>
    where
        H: Hal + ?Sized,
        M: Mmio,
        D2: DmaBuffer,
    {
        let plan = self.plan_ste(sid, target)?;
        // "Many of the entry structures have pointers to other structures
        // that need to have their updates be visible before any writes of
        // the entry happen."
        hal.fence(Fence::DmaWrite);
        for step in plan.steps() {
            self.store_step(sid, step)?;
            cmdq.issue(hal, [Cmd::cfgi_ste(sid, true)]).await?;
        }
        if self.prefetch {
            // "It's likely that we'll want to use the new STE soon"
            let r = cmdq.submit(hal, [Cmd::prefetch_cfg(sid)].into_iter(), false);
            ignore(hal, Wait::Prefetch { sid }, r);
        }
        Ok(())
    }

    /// The table memory (the linear or level-1 table).
    pub fn buffer(&self) -> &D {
        &self.base
    }

    /// Give the memory back: the linear or level-1 table, then each
    /// level-2 table with its level-1 index.
    pub fn into_buffers(self) -> (D, [Option<(u32, D)>; L2]) {
        (self.base, self.l2)
    }
}

/// Write the qwords of `next` that differ from `cur` at `off`, in index
/// order, each one 64-bit store, then make them visible.
pub(crate) fn store_qwords<D: DmaBuffer>(buf: &mut D, off: usize, cur: &Image, next: &Image) {
    let ch = changed(cur, next);
    for (i, q) in next.iter().enumerate() {
        if ch & (1 << i) != 0 {
            buf.write_u64_le(off + i * 8, *q);
        }
    }
    buf.sync_for_device(off, ENTRY_QWORDS * 8);
}
