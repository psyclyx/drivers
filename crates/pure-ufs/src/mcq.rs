//! Multi-circular queue mode (UFSHCI 4.0 §5.9, §7.4; Linux `ufs-mcq.c`,
//! `ufshcd_send_command()` with `mcq_enabled`, `ufshcd-priv.h` SQ/CQ slot
//! helpers).
//!
//! A [`HwQueue`] is one submission queue of 32-byte UTRDs with its tail
//! doorbell (`SQTP`, in bytes), one completion queue of 32-byte CQEs with
//! its head doorbell (`CQHP`), a [`UcdPool`] for its tags, and the tag
//! masks. Queues share nothing: each owns a disjoint tag range
//! (`base..base + depth`, at most 64 tags), its own memory and its own
//! register blocks, so different CPUs drive different queues with no
//! coordination.
//!
//! Both rings have `depth + 1` entries (Linux: `max_entries = nutrs + 1`),
//! so at most `depth` requests are outstanding and the SQ never overflows;
//! the SQ head is refreshed from `SQHP` only when the ring looks full.
//!
//! ## Completion
//!
//! A completion scan is one `CQTP` read, a [`Fence::DmaRead`], then per
//! entry the CQE (tag from `task_tag` on UFSHCI 4.1+, else from the UCD
//! address, `ufshcd_mcq_get_tag()`), 16 bytes of response UPIU, and one
//! `CQHP` write at the end (`ufshcd_mcq_poll_cqe_lock()`).

use pure_hw::{
    BusAddr, ConstShift, DescRing, DmaBuffer, DmaBytes, Fence, Hal, Mmio, Reg, Segment,
    wait::wait_for,
};

use crate::ctrl::Timeouts;
use crate::error::{Error, Invalid, IssueError, Wait};
use crate::list::{check_reach, read_sense};
use crate::queue::{Completion, Queue, Tag, TagSet};
use crate::quirks::Quirks;
use crate::regs::{mcq_cfg, mcq_opr};
use crate::ucd::UcdPool;
use crate::wire::upiu::{self, RequestUpiu, SENSE_SIZE};
use crate::wire::utrd::{CQE_SIZE, CqEntry, DataDirection, LIST_ALIGN, UTRD_SIZE};

/// Byte offsets (in the BAR) of one queue's register blocks.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct McqRegs {
    /// Queue configuration block (`SQATTR` ...).
    pub cfg: usize,
    /// SQ doorbell block (`SQHP`, `SQTP`, `SQRTC`, `SQCTI`, `SQRTS`).
    pub sqd: usize,
    /// SQ interrupt status block.
    pub sqis: usize,
    /// CQ doorbell block (`CQHP`, `CQTP`).
    pub cqd: usize,
    /// CQ interrupt status block (`CQIS`, `CQIE`, `MCQIACR`).
    pub cqis: usize,
}

/// What a hardware queue needs, from
/// [`Controller::mcq_queue_config`](crate::ctrl::Controller::mcq_queue_config).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct McqConfig {
    /// Hardware queue index (also its CQ id).
    pub id: u8,
    /// First tag.
    pub base: u8,
    /// Tags (1..=64). The ring has `depth + 1` entries.
    pub depth: u8,
    /// PRDT entries per command descriptor.
    pub prdt_entries: u16,
    /// `CAP.64AS`.
    pub s64: bool,
    /// Controller quirks.
    pub quirks: Quirks,
    /// The CQE carries the task tag (UFSHCI 4.1+); otherwise the tag is
    /// derived from the UCD address.
    pub tag_in_cqe: bool,
    /// Enable the CQ's tail-entry-push interrupt (`CQIE`; Linux skips it
    /// for poll queues).
    pub cq_interrupt: bool,
    /// Set the UTRD interrupt bit.
    pub interrupt: bool,
    /// Register blocks.
    pub regs: McqRegs,
}

impl McqConfig {
    /// Ring entries (`max_entries`).
    #[inline]
    #[must_use]
    pub const fn entries(&self) -> u32 {
        self.depth as u32 + 1
    }
    /// Bytes of SQ memory (1 KiB aligned).
    #[inline]
    #[must_use]
    pub const fn sq_bytes(&self) -> usize {
        self.entries() as usize * UTRD_SIZE
    }
    /// Bytes of CQ memory (1 KiB aligned).
    #[inline]
    #[must_use]
    pub const fn cq_bytes(&self) -> usize {
        self.entries() as usize * CQE_SIZE
    }
    /// Bytes of command descriptor memory (128-byte aligned).
    #[inline]
    #[must_use]
    pub const fn ucd_bytes(&self) -> usize {
        self.depth as usize * crate::ucd::ucd_size(self.prdt_entries)
    }
}

/// `ufshcd_mcq_get_tag()` without the controller: from a CQE, the tag
/// index within a queue whose UCDs start at `ucd_base`, or `None` if the
/// entry names nothing in the queue.
#[inline]
#[must_use]
pub const fn cqe_index(
    cqe: &CqEntry,
    tag_in_cqe: bool,
    tag_base: u8,
    depth: u8,
    ucd_base: u64,
    ucd_size: usize,
) -> Option<u32> {
    if tag_in_cqe {
        let Some(i) = cqe.task_tag.checked_sub(tag_base) else {
            return None;
        };
        if i < depth { Some(i as u32) } else { None }
    } else {
        crate::ucd::index_of(cqe.ucd_base(), ucd_base, ucd_size, depth as u32)
    }
}

/// One MCQ hardware queue: SQ + CQ + command descriptors + tag state.
pub struct HwQueue<H: Hal> {
    cfg: McqConfig,
    mmio: H::Mmio,
    sq: DescRing<H::Dma, ConstShift<5>>,
    cq: H::Dma,
    cq_head: u32,
    ucds: UcdPool<H::Dma>,
    reserved: u64,
    issued: u64,
    /// Completions [`take`](Queue::take) read off the CQ while looking for
    /// another tag, kept for the data path.
    deferred: u64,
    deferred_ocs: [u8; 64],
    running: bool,
}

#[inline(always)]
const fn mask_of(depth: u8) -> u64 {
    if depth >= 64 {
        u64::MAX
    } else {
        (1 << depth) - 1
    }
}

impl<H: Hal> HwQueue<H> {
    /// Assemble a queue over caller memory: `sq` and `cq` of
    /// [`McqConfig::sq_bytes`]/[`cq_bytes`](McqConfig::cq_bytes) (1 KiB
    /// aligned), `ucds` of [`McqConfig::ucd_bytes`] (128-byte aligned).
    /// Writes nothing.
    pub fn new(
        cfg: McqConfig,
        mmio: H::Mmio,
        sq: H::Dma,
        cq: H::Dma,
        ucds: H::Dma,
    ) -> Result<Self, Error> {
        if cfg.depth == 0 || cfg.depth > 64 {
            return Err(Invalid::Depth {
                depth: u32::from(cfg.depth),
                max: 64,
            }
            .into());
        }
        if u32::from(cfg.base) + u32::from(cfg.depth) > 256 {
            return Err(Invalid::TagRange {
                base: u32::from(cfg.base),
                depth: u32::from(cfg.depth),
            }
            .into());
        }
        check_reach(&sq, cfg.s64)?;
        check_reach(&cq, cfg.s64)?;
        check_reach(&ucds, cfg.s64)?;
        if cq.len() < cfg.cq_bytes() {
            return Err(Invalid::BufferTooSmall {
                need: cfg.cq_bytes(),
                have: cq.len(),
            }
            .into());
        }
        if !cq.bus_addr().is_aligned(LIST_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: LIST_ALIGN }.into());
        }
        let sq =
            DescRing::new(sq, cfg.entries(), ConstShift::<5>, LIST_ALIGN).map_err(Invalid::from)?;
        let ucds = UcdPool::new(
            ucds,
            u32::from(cfg.depth),
            cfg.prdt_entries,
            cfg.quirks.contains(Quirks::PRDT_BYTE_GRAN),
            cfg.s64,
        )?;
        Ok(Self {
            cfg,
            mmio,
            sq,
            cq,
            cq_head: 0,
            ucds,
            reserved: 0,
            issued: 0,
            deferred: 0,
            deferred_ocs: [0; 64],
            running: false,
        })
    }

    /// The configuration.
    #[inline(always)]
    #[must_use]
    pub const fn config(&self) -> &McqConfig {
        &self.cfg
    }
    /// The hardware queue index.
    #[inline(always)]
    #[must_use]
    pub const fn id(&self) -> u8 {
        self.cfg.id
    }
    /// Is the queue enabled?
    #[inline(always)]
    #[must_use]
    pub const fn is_running(&self) -> bool {
        self.running
    }
    /// Bus address of the SQ.
    #[inline]
    #[must_use]
    pub fn sq_addr(&self) -> BusAddr {
        self.sq.bus_addr()
    }
    /// Bus address of the CQ.
    #[inline]
    #[must_use]
    pub fn cq_addr(&self) -> BusAddr {
        self.cq.bus_addr()
    }
    /// The command descriptors.
    #[inline]
    #[must_use]
    pub fn ucds(&self) -> &UcdPool<H::Dma> {
        &self.ucds
    }
    /// The register region.
    #[inline(always)]
    pub fn mmio(&self) -> &H::Mmio {
        &self.mmio
    }
    /// The CQ and command descriptor buffers, mutably: a benchmark's or
    /// test's stand-in for the controller posts CQEs and responses through
    /// these.
    pub fn buffers_mut(&mut self) -> (&mut H::Dma, &mut UcdPool<H::Dma>) {
        (&mut self.cq, &mut self.ucds)
    }

    #[inline(always)]
    fn reg(off: usize, r: Reg<u32>) -> Reg<u32> {
        Reg::new(off + r.offset)
    }

    /// Program the queue (`ufshcd_mcq_make_queues_operational()`, one
    /// iteration): SQ/CQ base addresses, the four doorbell / interrupt
    /// status address offsets, indices back to 0, `CQIE`, then `CQATTR`
    /// and `SQATTR` with the enable bit.
    pub fn make_operational(&mut self) {
        let r = self.cfg.regs;
        let m = &self.mmio;
        let sq = self.sq.bus_addr().0;
        let cq = self.cq.bus_addr().0;
        m.write(Self::reg(r.cfg, mcq_cfg::REG_SQLBA), sq as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_SQUBA), (sq >> 32) as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_SQDAO), r.sqd as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_SQISAO), r.sqis as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_CQLBA), cq as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_CQUBA), (cq >> 32) as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_CQDAO), r.cqd as u32);
        m.write(Self::reg(r.cfg, mcq_cfg::REG_CQISAO), r.cqis as u32);
        // "Reinitializing is needed upon HC reset"
        self.sq.reset();
        self.cq_head = 0;
        self.deferred = 0;
        let len = self.cfg.cq_bytes();
        self.cq.zero(0, len);
        self.cq.sync_for_device(0, len);
        if self.cfg.cq_interrupt {
            m.write(Self::reg(r.cqis, mcq_opr::REG_CQIE), 1);
        }
        let n = self.cfg.entries();
        m.write(
            Self::reg(r.cfg, mcq_cfg::REG_CQATTR),
            mcq_cfg::attr(n, 0, false),
        );
        m.write(
            Self::reg(r.cfg, mcq_cfg::REG_SQATTR),
            mcq_cfg::attr(n, u32::from(self.cfg.id), true),
        );
        self.running = true;
    }

    /// Stop issuing (the controller was disabled).
    pub fn set_stopped(&mut self) {
        self.running = false;
    }

    /// Issue a SCSI command (as [`TransferList::issue`](crate::list::TransferList::issue)).
    #[inline]
    pub fn issue(
        &mut self,
        hal: &H,
        tag: Tag,
        lun: u8,
        cmd: &pure_scsi::Command,
        priority: bool,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let dir = DataDirection::from_scsi(cmd.direction);
        let mut flags = dir.upiu_flags();
        if priority {
            flags |= upiu::flags::CP;
        }
        let u = upiu::command(lun, tag.0, flags, cmd.data_len, cmd.cdb.as_bytes());
        self.issue_upiu(hal, tag, &u, &[], dir, segments)
    }

    #[inline(always)]
    fn index(&self, tag: Tag) -> Option<u32> {
        let i = tag.0.checked_sub(self.cfg.base)?;
        (i < self.cfg.depth).then_some(u32::from(i))
    }

    /// The CQ tail the controller reports, as an entry index (`None` if
    /// out of range: a corrupt or vanished device).
    #[inline(always)]
    fn cq_tail(&self) -> Option<u32> {
        let t = self
            .mmio
            .read(Self::reg(self.cfg.regs.cqd, mcq_opr::REG_CQTP))
            / CQE_SIZE as u32;
        (t < self.cfg.entries()).then_some(t)
    }

    /// Is a completion pending? One `CQTP` load and a compare (or a
    /// deferred one).
    #[inline(always)]
    #[must_use]
    pub fn has_completions(&self) -> bool {
        self.deferred != 0 || self.cq_tail().is_some_and(|t| t != self.cq_head)
    }

    /// Read the CQE at the head and advance; `(index, ocs)` or `None` for
    /// an entry naming no tag of this queue.
    #[inline(always)]
    fn pop_cqe(&mut self) -> Option<(u32, u8)> {
        let off = self.cq_head as usize * CQE_SIZE;
        self.cq.sync_for_cpu(off, CQE_SIZE);
        let cqe = CqEntry::read(&DmaBytes(&self.cq), off);
        self.cq_head += 1;
        if self.cq_head == self.cfg.entries() {
            self.cq_head = 0;
        }
        let i = cqe_index(
            &cqe,
            self.cfg.tag_in_cqe,
            self.cfg.base,
            self.cfg.depth,
            self.ucds.addr(0).0,
            self.ucds.ucd_size(),
        )?;
        (self.issued & (1 << i) != 0).then_some((i, cqe.ocs()))
    }

    #[inline(always)]
    fn ring_cq_head(&self) {
        self.mmio.write(
            Self::reg(self.cfg.regs.cqd, mcq_opr::REG_CQHP),
            self.cq_head * CQE_SIZE as u32,
        );
    }

    #[inline(always)]
    fn completion(&self, i: u32, ocs: u8) -> Completion {
        let (header, residual) = self.ucds.response(i);
        Completion {
            tag: Tag(self.cfg.base + i as u8),
            ocs,
            header,
            residual,
        }
    }

    /// Drain completions: deferred ones first, then the CQ up to `CQTP`;
    /// `CQHP` is written once when the iterator is dropped.
    #[inline]
    pub fn completions<'a>(&'a mut self, hal: &'a H) -> Completions<'a, H> {
        let tail = self.cq_tail().unwrap_or(self.cq_head);
        if tail != self.cq_head || self.deferred != 0 {
            hal.fence(Fence::DmaRead);
        }
        let moved = tail != self.cq_head;
        Completions {
            q: self,
            tail,
            moved,
        }
    }

    /// Acknowledge this queue's CQ interrupt status (`CQIS`, RW1C) and
    /// return what was set (`ufshcd_handle_mcq_cq_events()`).
    #[inline]
    pub fn ack_cq_events(&self) -> u32 {
        let r = Self::reg(self.cfg.regs.cqis, mcq_opr::REG_CQIS);
        let ev = self.mmio.read(r);
        if ev != 0 {
            self.mmio.write(r, ev);
        }
        ev
    }

    /// The sense data of `tag`'s response.
    #[must_use]
    pub fn sense(&self, tag: Tag) -> ([u8; SENSE_SIZE], usize) {
        match self.index(tag) {
            Some(i) => read_sense(&self.ucds, i),
            None => ([0; SENSE_SIZE], 0),
        }
    }

    #[inline(always)]
    fn forget(&mut self, bit: u64) {
        self.issued &= !bit;
        self.reserved &= !bit;
        self.deferred &= !bit;
    }

    async fn sq_run_state(
        &self,
        hal: &H,
        timeouts: &Timeouts,
        cmd: u32,
        want_stopped: bool,
    ) -> Result<(), Error> {
        let sqd = self.cfg.regs.sqd;
        self.mmio.write(Self::reg(sqd, mcq_opr::REG_SQRTC), cmd);
        let m = &self.mmio;
        wait_for(hal, timeouts.mcq, timeouts.mcq_poll, || {
            let v = m.read(Self::reg(sqd, mcq_opr::REG_SQRTS));
            if v == u32::MAX {
                return Some(Err(Error::ControllerGone));
            }
            ((v & mcq_opr::SQ_STS != 0) == want_stopped).then_some(Ok(()))
        })
        .await
        .unwrap_or_else(|t| {
            Err(Error::Timeout {
                waiting_for: Wait::SqRunState { queue: self.cfg.id },
                timeout: t,
            })
        })
    }
}

impl<H: Hal> Queue<H> for HwQueue<H> {
    #[inline]
    fn tags(&self) -> core::ops::Range<u16> {
        u16::from(self.cfg.base)..u16::from(self.cfg.base) + u16::from(self.cfg.depth)
    }

    #[inline(always)]
    fn reserve(&mut self) -> Option<Tag> {
        let free = !self.reserved & mask_of(self.cfg.depth) & !1;
        if free == 0 {
            return None;
        }
        let i = free.trailing_zeros();
        self.reserved |= 1 << i;
        Some(Tag(self.cfg.base + i as u8))
    }

    #[inline]
    fn reserve_devman(&mut self) -> Option<Tag> {
        if self.reserved & 1 != 0 {
            return None;
        }
        self.reserved |= 1;
        Some(Tag(self.cfg.base))
    }

    #[inline(always)]
    fn release(&mut self, tag: Tag) {
        if let Some(i) = self.index(tag) {
            self.forget(1 << i);
        }
    }

    #[inline]
    fn issue_upiu(
        &mut self,
        hal: &H,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let i = self.index(tag).ok_or(IssueError::TagOutOfRange)?;
        let bit = 1u64 << i;
        if self.reserved & bit == 0 {
            return Err(IssueError::NotReserved);
        }
        if self.issued & bit != 0 {
            return Err(IssueError::TagBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        let prdt = self.ucds.prepare(i, upiu, data, segments)?;
        let utrd = self.ucds.utrd(i, dir, self.cfg.interrupt, prdt);
        if self.sq.is_full() {
            // At most `depth` requests are outstanding in a ring of
            // `depth + 1`, so a full ring only means the head is stale.
            let h = self
                .mmio
                .read(Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQHP))
                / UTRD_SIZE as u32;
            let _ = self.sq.set_head(h);
        }
        let Some(_) = self.sq.push(&utrd) else {
            return Err(IssueError::TagBusy);
        };
        self.issued |= bit;
        // ufshcd_inc_sq_tail(): writel(sq_tail_slot * sizeof(utrd), mcq_sq_tail).
        let tail = self.sq.tail().0 * UTRD_SIZE as u32;
        let m = &self.mmio;
        let r = Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQTP);
        self.sq.ring_doorbell_with(hal, || m.write(r, tail));
        Ok(())
    }

    fn take(&mut self, hal: &H, tag: Tag) -> Option<Completion> {
        let i = self.index(tag)?;
        let bit = 1u64 << i;
        if self.deferred & bit != 0 {
            let c = self.completion(i, self.deferred_ocs[i as usize]);
            self.forget(bit);
            return Some(c);
        }
        let tail = self.cq_tail()?;
        if tail == self.cq_head {
            return None;
        }
        hal.fence(Fence::DmaRead);
        let mut found = None;
        while self.cq_head != tail {
            if let Some((j, ocs)) = self.pop_cqe() {
                if j == i {
                    found = Some(self.completion(i, ocs));
                    self.forget(bit);
                    break;
                }
                self.deferred |= 1 << j;
                self.deferred_ocs[j as usize] = ocs;
            }
        }
        self.ring_cq_head();
        found
    }

    #[inline]
    fn read_response(&self, tag: Tag, off: usize, dst: &mut [u8]) {
        if let Some(i) = self.index(tag) {
            self.ucds.read_response(i, off, dst);
        }
    }

    #[inline]
    fn lun(&self, tag: Tag) -> u8 {
        self.index(tag).map_or(0, |i| self.ucds.lun(i))
    }

    #[inline]
    fn outstanding(&self) -> TagSet {
        TagSet {
            base: self.cfg.base,
            mask: self.issued,
        }
    }

    /// `ufshcd_mcq_sq_cleanup()`: stop the SQ, write the nexus
    /// (`lun << 8 | tag`) to `SQCTI`, set `SQ_ICU`, wait for `SQRTS.CUS`,
    /// start the SQ again. The tag stays outstanding until the cleanup's
    /// completion entry is consumed or the tag is released.
    async fn clear(&mut self, hal: &H, timeouts: &Timeouts, tag: Tag) -> Result<(), Error> {
        if self.index(tag).is_none() {
            return Ok(());
        }
        if self.cfg.quirks.contains(Quirks::MCQ_BROKEN_RTC) {
            return Err(Error::Timeout {
                waiting_for: Wait::SqCleanup { queue: self.cfg.id },
                timeout: pure_hw::Timeout {
                    after: core::time::Duration::ZERO,
                },
            });
        }
        self.sq_run_state(hal, timeouts, mcq_opr::SQ_STOP, true)
            .await?;
        let sqd = self.cfg.regs.sqd;
        let nexus = (u32::from(self.lun(tag)) << 8) | u32::from(tag.0);
        self.mmio.write(Self::reg(sqd, mcq_opr::REG_SQCTI), nexus);
        let rtc = self.mmio.read(Self::reg(sqd, mcq_opr::REG_SQRTC));
        self.mmio
            .write(Self::reg(sqd, mcq_opr::REG_SQRTC), rtc | mcq_opr::SQ_ICU);
        let m = &self.mmio;
        let r = wait_for(hal, timeouts.mcq, timeouts.mcq_poll, || {
            let v = m.read(Self::reg(sqd, mcq_opr::REG_SQRTS));
            if v == u32::MAX {
                return Some(Err(Error::ControllerGone));
            }
            (v & mcq_opr::SQ_CUS != 0).then_some(Ok(()))
        })
        .await
        .unwrap_or_else(|t| {
            Err(Error::Timeout {
                waiting_for: Wait::SqCleanup { queue: self.cfg.id },
                timeout: t,
            })
        });
        let s = self
            .sq_run_state(hal, timeouts, mcq_opr::SQ_START, false)
            .await;
        r.and(s)
    }

    #[inline]
    fn abort_all(&mut self) -> TagSet {
        let m = self.issued | self.deferred;
        self.forget(m);
        TagSet {
            base: self.cfg.base,
            mask: m,
        }
    }
}

/// Iterator over a hardware queue's completions; see [`HwQueue::completions`].
pub struct Completions<'a, H: Hal> {
    q: &'a mut HwQueue<H>,
    tail: u32,
    moved: bool,
}

impl<H: Hal> Iterator for Completions<'_, H> {
    type Item = Completion;
    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let q = &mut *self.q;
        if q.deferred != 0 {
            let i = q.deferred.trailing_zeros();
            let c = q.completion(i, q.deferred_ocs[i as usize]);
            q.forget(1 << i);
            return Some(c);
        }
        while q.cq_head != self.tail {
            if let Some((i, ocs)) = q.pop_cqe() {
                let c = q.completion(i, ocs);
                q.forget(1 << i);
                return Some(c);
            }
        }
        None
    }
}

impl<H: Hal> Drop for Completions<'_, H> {
    fn drop(&mut self) {
        if self.moved {
            // Entries not yet yielded still advance the head: drain them
            // into the deferred set so the doorbell covers them.
            while self.q.cq_head != self.tail {
                if let Some((i, ocs)) = self.q.pop_cqe() {
                    self.q.deferred |= 1 << i;
                    self.q.deferred_ocs[i as usize] = ocs;
                }
            }
            self.q.ring_cq_head();
        }
    }
}
