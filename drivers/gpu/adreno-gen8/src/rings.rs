//! Several rings, of which the more urgent interrupts the less urgent
//! (`adreno_gen8_preempt.c`, upstream `a8xx_preempt.c`).
//!
//! The command processor runs one ring at a time. To change to another the
//! host names that one's *record*, a piece of memory that says where the
//! ring is and holds everything the GPU had in it when it was last put aside.
//! The microcode finds a place to stop, saves what runs into its own record,
//! loads the other and raises an interrupt.
//!
//! All decisions are in [`Rings::drive`]. Call it after each submission, each
//! interrupt, and at the time it returns. It takes what the interrupt says
//! from a register, so a lost one costs time and nothing else.
//!
//! # What a stream has to do
//!
//! Between submissions nothing is needed. Within one
//! ([`Preemption::level`] 1 and up) a stream has to mark its bins, and to
//! restore the state it set itself, as Mesa and the vendor's user space do.
use crate::chip::Chip;
use crate::config::Preemption;
use crate::queue::{
    Code, Completion, Doorbell, Global, PAGE, Queue, RB_CNTL, RING_BYTES, SPAN, Stream, Table,
    check_buffer, check_globals,
};
use crate::regs::{self, FenceStatus};
use crate::sqe::Microcode;
use crate::{Error, Fault, Invalid, Result, Wait, pm4};
use core::time::Duration;
use gpu::Point;
use hw::time::Instant;
use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, Reg, Sleep, wait};
use iommu::prot::Prot;

/// Records lie on this boundary (`gen8_preemption_ringbuffer_init()`).
const ALIGN: u64 = 0x4000;

/// Words of `struct gen8_cp_preemption_record`.
const MAGIC: usize = 0;
const CNTL: usize = 16;
const WPTR: usize = 24;
const RPTR_ADDR: usize = 32;
const RBASE: usize = 40;
const BV_RPTR_ADDR: usize = 56;
/// `GEN8_CP_CTXRECORD_MAGIC_REF`.
const RECORD_MAGIC: u32 = 0xae39_9d6e;

/// Words of `struct gen8_cp_smmu_info`.
const TTBR0: usize = 8;
const ASID: usize = 16;
const CONTEXTIDR: usize = 20;
/// `GEN8_CP_SMMU_INFO_MAGIC_REF`.
const INFO_MAGIC: u32 = 0x2413_50d5;
/// Where in the same page the packets are that run after a change.
const AMBLE: usize = 0x100;

/// The `i`th record: they come after the page at `info`.
pub(crate) const fn record_at(info: u64, len: usize, i: usize) -> u64 {
    let stride = (len as u64).next_multiple_of(ALIGN);
    info + ALIGN + stride * i as u64
}

/// `CP_CONTEXT_SWITCH_CNTL`: change, and not done yet.
const STOP: u32 = 1;

/// The memory of `R` rings. Page aligned, whole pages.
#[derive(Debug)]
pub struct RingPages<D, const R: usize> {
    /// [`RING_WORDS`](crate::RING_WORDS) words for each, the most urgent one
    /// first.
    pub rings: [D; R],
    /// One page for each: fences and read pointers.
    pub shared: [D; R],
    /// [`Rings::record_bytes`] for each.
    pub records: [D; R],
    /// One page: the table of the ring to come.
    pub info: D,
    /// One page: registers the microcode restores.
    pub restore: D,
    /// The microcode, rounded up to pages.
    pub microcode: D,
}

/// The registers that change rings, for the context that submits.
#[derive(Debug, Clone)]
pub struct Switch<M> {
    pub(crate) bell: Doorbell<M>,
    /// For the GMU to wake.
    pub(crate) awake: Bound,
}

impl<M: Mmio> Switch<M> {
    /// Write a register behind the GMU's fence until it lets it through
    /// (`gen8_fenced_write()`).
    async fn write<H>(&self, hal: &H, reg: Reg<u32>, value: u32) -> Result<()>
    where
        H: Sleep + Diag + ?Sized,
    {
        let Doorbell { core, gmu, bound } = &self.bell;
        let mut wait = wait::Paced::start(hal, Wait::Switch, *bound);
        loop {
            core.write(reg, value);
            let status = gmu.read(regs::GMUAO_AHB_FENCE_STATUS);
            if status.is_all_ones() {
                return Err(Error::Gone);
            }
            if !status.is_set(FenceStatus::WRITE_DROPPED_1) {
                wait.ready(());
                return Ok(());
            }
            wait.not_yet(status.0).await?;
        }
    }
    /// Keep the core on while it changes rings. Else it could collapse
    /// between two of the writes, none of which counts as work.
    fn keep(&self, on: bool) {
        let gmu = &self.bell.gmu;
        gmu.write(regs::GMUCX_PWR_COL_PREEMPTION_KEEPALIVE, u32::from(on));
    }
    fn is_changing(&self) -> Result<bool> {
        let cntl = self.bell.core.read(regs::CP_CONTEXT_SWITCH_CNTL);
        if cntl == u32::MAX {
            return Err(Error::Gone);
        }
        Ok(cntl & STOP != 0)
    }
}

/// `R` rings of up to `N` submissions of up to `S` streams each. Ring 0 is
/// the most urgent.
#[derive(Debug)]
pub struct Rings<D, const R: usize, const N: usize, const S: usize = 4> {
    queues: [Queue<D, N, S>; R],
    records: [D; R],
    record_len: usize,
    info: D,
    base: u64,
    how: Preemption,
    /// The one the GPU is in.
    now: usize,
    /// The one it changes to, and until when it may take.
    to: Option<(usize, Instant)>,
    /// The core is kept on.
    kept: bool,
}

impl<D: DmaBuffer, const R: usize, const N: usize, const S: usize> Rings<D, R, N, S> {
    /// Linux has four (`KGSL_PRIORITY_MAX_RB_LEVELS`).
    const SOME: () = assert!(R > 1 && R <= 8, "two rings or more");

    /// Bytes of one record. Linux saves the on-chip memory's share for the
    /// most urgent ring, which nothing interrupts; here all are alike.
    #[must_use]
    pub fn record_bytes(chip: &Chip, microcode: &Microcode<'_>) -> usize {
        let record = microcode.record(chip.gmu_revision).unwrap_or(chip.record);
        let gmem = if record.whole { 0 } else { chip.gmem as usize };
        (record.total as usize * 1024 + gmem).next_multiple_of(PAGE)
    }

    /// Bytes that the globals take in every space.
    #[must_use]
    pub const fn span(record_bytes: usize) -> u64 {
        record_at(SPAN * R as u64, record_bytes, R)
    }

    /// Lay the rings out with the globals at `base`, on a boundary of 16
    /// KiB, in every space. `timelines` name their points: all different.
    pub fn new(
        chip: &'static Chip,
        pages: RingPages<D, R>,
        microcode: &Microcode<'_>,
        base: u64,
        timelines: [u32; R],
        how: Preemption,
    ) -> Result<Self> {
        const { Self::SOME };
        let record_len = Self::record_bytes(chip, microcode);
        check_globals(chip, base, Self::span(record_len))?;
        if !base.is_multiple_of(ALIGN) {
            return Err(Invalid::Globals { base }.into());
        }
        let RingPages {
            rings,
            shared,
            records,
            info,
            restore,
            microcode: code,
        } = pages;
        for buf in &rings {
            check_buffer(buf, RING_BYTES)?;
        }
        for buf in shared.iter().chain([&info]) {
            check_buffer(buf, PAGE)?;
        }
        for buf in &records {
            check_buffer(buf, record_len)?;
        }
        let mut code = Some(Code::new(restore, code, microcode)?);
        let mut parts = rings.into_iter().zip(shared);
        let queues = core::array::from_fn(|i| {
            let (ring, shared) = parts.next().expect("as many as rings");
            let base = base + i as u64 * SPAN;
            Queue::lay_out(chip, (ring, shared, code.take()), base, timelines[i])
        });
        let mut all = Self {
            queues,
            records,
            record_len,
            info,
            base,
            how,
            now: 0,
            to: None,
            kept: false,
        };
        for i in 0..R {
            let (record, amble) = (all.record_va(i), all.info_va() + AMBLE as u64);
            all.queues[i].set_aside(record, amble);
        }
        Ok(all)
    }

    pub(crate) const fn info_va(&self) -> u64 {
        self.base + SPAN * R as u64
    }
    const fn record_va(&self, i: usize) -> u64 {
        record_at(self.info_va(), self.record_len, i)
    }

    /// What every address space has to map before a submission names it.
    pub fn globals(&self) -> impl Iterator<Item = Global> + '_ {
        const DATA: Prot = Prot::RW.with(Prot::PRIV).with(Prot::NOEXEC);
        let info = Global {
            va: self.info_va(),
            pa: self.info.bus_addr(),
            len: PAGE as u64,
            prot: Prot::READ.with(Prot::PRIV),
        };
        let record = |(i, r): (usize, &D)| Global {
            va: self.record_va(i),
            pa: r.bus_addr(),
            len: self.record_len as u64,
            prot: DATA,
        };
        let rings = self.queues.iter().flat_map(Queue::globals);
        let records = self.records.iter().enumerate().map(record);
        rings.chain(records).chain([info])
    }

    // ---- submission --------------------------------------------------------

    fn ring(&mut self, level: usize) -> Result<&mut Queue<D, N, S>> {
        let bad = Invalid::Priority(level as u8);
        self.queues.get_mut(level).ok_or(Error::Invalid(bad))
    }

    /// As [`Queue::submit`], in the ring of this level. Then call
    /// [`drive`](Self::drive): the core may sleep, or be in another ring.
    pub fn submit<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        switch: &Switch<M>,
        level: usize,
        table: Table,
        streams: &[Stream],
    ) -> Result<Point> {
        let here = level == self.now && self.to.is_none();
        let bell = here.then_some(&switch.bell);
        let sent = self.ring(level)?.submit_to(b, bell, table, streams)?;
        Ok(sent.point)
    }

    /// See to it that the most urgent ring with work runs
    /// (`gen8_preemption_trigger()`, `gen8_preemption_callback()`).
    ///
    /// While the GPU changes rings, returns until when it may: call again
    /// then, or after an interrupt. An error means that it is stuck:
    /// recover. If dropped, call it again.
    pub async fn drive<H, M>(&mut self, hal: &H, switch: &Switch<M>) -> Result<Option<Instant>>
    where
        H: Barrier + Sleep + Diag + ?Sized,
        M: Mmio,
    {
        if !self.is_live() {
            return Err(Invalid::Asleep.into());
        }
        loop {
            if let Some((level, until)) = self.to {
                if switch.is_changing()? {
                    if hal.now() >= until {
                        return Err(Fault::Preemption { level: level as u8 }.into());
                    }
                    return Ok(Some(until));
                }
                (self.now, self.to) = (level, None);
            }
            let urgent = (0..R).find(|i| self.queues[*i].running(hal).is_some());
            // What came since its record was written, or found the core
            // collapsed.
            self.queues[self.now].flush(hal, &switch.bell).await?;
            match urgent {
                Some(next) if next != self.now => self.change(hal, switch, next).await?,
                _ => {
                    if self.kept {
                        switch.keep(false);
                        self.kept = false;
                    }
                    return Ok(None);
                }
            }
        }
    }
    async fn change<H, M>(&mut self, hal: &H, switch: &Switch<M>, next: usize) -> Result<()>
    where
        H: Barrier + Sleep + Diag + ?Sized,
        M: Mmio,
    {
        let (tail, table) = (self.queues[next].tail(), self.queues[next].table_now());
        let record = &mut self.records[next];
        // The GPU has written next to it.
        record.sync_for_cpu(0, 64);
        record.write_u32_le(WPTR, tail);
        record.sync_for_device(0, 64);
        self.info.write_u64_le(TTBR0, table.ttbr0);
        self.info.write_u32_le(CONTEXTIDR, table.tag);
        self.info.sync_for_device(0, 64);
        hal.fence(Fence::DmaWrite);
        switch.keep(true);
        self.kept = true;
        let va = self.record_va(next);
        let (lo, hi) = (va as u32, (va >> 32) as u32);
        let first = regs::CP_CONTEXT_SWITCH_PNSR_ADDR_LO;
        switch.write(hal, first, lo).await?;
        // The fence opens before the firmware has finished waking up, and
        // must not be disturbed (`gen8_gmu_wait_for_active_transition()`).
        let state = || {
            let s = switch.bell.gmu.read(regs::GMUCX_RPMH_POWER_STATE);
            (s & 0xf == regs::IDLE_ACTIVE || s == u32::MAX).then_some(s)
        };
        if wait::until(hal, Wait::Active, switch.awake, state).await? == u32::MAX {
            return Err(Error::Gone);
        }
        for (reg, value) in [
            (regs::CP_CONTEXT_SWITCH_PNSR_ADDR_HI, hi),
            // No protected work, and no record of the user's.
            (regs::CP_CONTEXT_SWITCH_PSR_ADDR_LO, 0),
            (regs::CP_CONTEXT_SWITCH_PSR_ADDR_HI, 0),
            (regs::CP_CONTEXT_SWITCH_NPR_ADDR_LO, 0),
            (regs::CP_CONTEXT_SWITCH_NPR_ADDR_HI, 0),
        ] {
            switch.write(hal, reg, value).await?;
        }
        let how = self.how;
        let cntl = STOP
            | (u32::from(how.level) & 3) << 6
            | u32::from(how.save_gmem) << 8
            | u32::from(how.skip_save) << 9;
        switch
            .write(hal, regs::CP_CONTEXT_SWITCH_CNTL, cntl)
            .await?;
        let limit = Duration::from_millis(u64::from(how.timeout_ms));
        self.to = Some((next, hal.now().saturating_add(limit)));
        self.queues[next].handed_over();
        Ok(())
    }

    // ---- completion --------------------------------------------------------

    /// The next finished submission of any ring, the urgent ones first. As
    /// [`Queue::poll`].
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<Completion> {
        self.queues.iter_mut().find_map(|q| q.poll(b))
    }
    /// Submissions not yet returned by [`poll`](Self::poll).
    #[must_use]
    pub fn outstanding(&self) -> usize {
        self.queues.iter().map(Queue::outstanding).sum()
    }
    /// What runs, for the [`Watchdog`](crate::Watchdog): a number that no
    /// two submissions share. `None` while the GPU changes rings, which has
    /// a limit of its own. A submission that comes back from being put aside
    /// starts afresh.
    #[must_use]
    pub fn running<B: Barrier + ?Sized>(&mut self, b: &B) -> Option<u64> {
        if self.to.is_some() {
            return None;
        }
        let seqno = self.queues[self.now].running(b)?;
        Some(seqno * R as u64 + self.now as u64)
    }
    /// The ring that the GPU was last known to be in.
    #[must_use]
    pub const fn level(&self) -> usize {
        self.now
    }
    /// As [`Queue::is_done`], for a point of any ring.
    #[must_use]
    pub fn is_done(&self, point: Point) -> Option<bool> {
        self.queues.iter().find_map(|q| q.is_done(point))
    }
    /// As [`Queue::holds`]. Each ring counts, also one that has run dry: the
    /// GPU goes back to the table a ring was left in. To let go of a table,
    /// submit nothing with the kernel's to the ring.
    #[must_use]
    pub fn holds(&self, table: Table) -> bool {
        self.queues.iter().any(|q| q.holds(table))
    }

    // ---- recovery ------------------------------------------------------------

    /// As [`Queue::settle`]. `ring` is [`Capture::base`](crate::Capture::base):
    /// the ring that the GPU was in. Only there something can have failed;
    /// what had been put aside runs again from its start.
    pub fn settle<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        fault: gpu::Fault,
        ttbr0: Option<u64>,
        ring: Option<u64>,
    ) -> Result<Option<Point>> {
        let at = |q: &Queue<D, N, S>| Some(q.ring_va()) == ring;
        let at = self.queues.iter().position(at).unwrap_or(self.now);
        let mut guilty = None;
        for (i, q) in self.queues.iter_mut().enumerate() {
            let point = if i == at {
                q.settle(b, fault, ttbr0)?
            } else {
                q.spare(b)?;
                None
            };
            guilty = guilty.or(point);
        }
        Ok(guilty)
    }
    /// As [`Queue::replay`]. Then call [`drive`](Self::drive).
    pub fn replay<B: Barrier + ?Sized, M: Mmio>(
        &mut self,
        b: &B,
        switch: &Switch<M>,
        mut keep: impl FnMut(Point, Table) -> bool,
    ) -> Result<()> {
        for (i, q) in self.queues.iter_mut().enumerate() {
            let here = i == self.now && self.to.is_none();
            q.replay_to(b, here.then_some(&switch.bell), &mut keep)?;
        }
        Ok(())
    }

    // ---- for the controller --------------------------------------------------

    /// The one the GPU starts in.
    pub(crate) const fn first(&mut self) -> &mut Queue<D, N, S> {
        &mut self.queues[0]
    }
    pub(crate) fn is_live(&self) -> bool {
        self.queues[0].live
    }
    pub(crate) fn set_live(&mut self, live: bool) {
        for q in &mut self.queues {
            q.live = live;
        }
    }
    /// Everything as after power-up (`gen8_reset_preempt_records()`,
    /// `gen8_preemption_start()`).
    pub(crate) fn restart(&mut self, kernel: Table) -> Result<()> {
        for q in &mut self.queues {
            q.restart(kernel)?;
        }
        for (q, record) in self.queues.iter().zip(&mut self.records) {
            // All of it, or the GPU would load what it saved before.
            record.zero(0, self.record_len);
            let [br, bv] = q.read_va();
            record.write_u32_le(MAGIC, RECORD_MAGIC);
            record.write_u32_le(CNTL, RB_CNTL);
            record.write_u64_le(RPTR_ADDR, br);
            record.write_u64_le(RBASE, q.ring_va());
            record.write_u64_le(BV_RPTR_ADDR, bv);
            record.sync_for_device(0, self.record_len);
        }
        self.info.zero(0, PAGE);
        self.info.write_u32_le(MAGIC, INFO_MAGIC);
        self.info.write_u64_le(TTBR0, kernel.ttbr0);
        // Nobody reads it. Linux makes sure that it would be noticed.
        self.info.write_u32_le(ASID, 0xdeca_fbad);
        for (i, w) in pm4::clear_counters().into_iter().enumerate() {
            self.info.write_u32_le(AMBLE + i * 4, w);
        }
        self.info.sync_for_device(0, PAGE);
        Ok(())
    }
    pub(crate) fn unplug(&mut self) {
        for q in &mut self.queues {
            q.unplug();
        }
        (self.now, self.to, self.kept) = (0, None, false);
    }
    pub(crate) const fn is_changing(&self) -> bool {
        self.to.is_some() || self.kept
    }
}
