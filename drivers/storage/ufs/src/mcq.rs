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

use hw::tags::TagSet;
use hw::{
    Barrier, BusAddr, ConstShift, DescRing, Diag, DmaBuffer, DmaBytes, Fence, Mmio, Reg, Segment,
    Sleep, wait,
};

use crate::ctrl::Timeouts;
use crate::error::{Error, Fault, Invalid, IssueError, Wait};
use crate::list::{check_reach, read_sense};
use crate::queue::{Completion, DevCmdSlot, Queue, Tag, Tags};
use crate::quirks::Quirks;
use crate::regs::{mcq_cfg, mcq_opr};
use crate::ucd::UcdPool;
use crate::wire::upiu::{self, RequestUpiu, SENSE_SIZE};
use crate::wire::utrd::{CQE_SIZE, CqEntry, DataDirection, LIST_ALIGN, UTRD_SIZE};

mod ice;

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
pub struct HwQueue<M, D> {
    cfg: McqConfig,
    mmio: M,
    sq: DescRing<D, ConstShift<5>>,
    cq: D,
    cq_head: u32,
    ucds: UcdPool<D>,
    ice: Option<qcom_ice::Profile>,
    slots: qcom_ice::keys::Slots,
    /// Data-path tags reserved, as indices from `base` (index 0, the
    /// device-management tag, is not usable here).
    tags: TagSet<u64>,
    issued: u64,
    /// Task management uses the cached LUN while the UCD belongs to DMA.
    luns: [u8; 64],
    /// Completions [`take`](Queue::take) read off the CQ while looking for
    /// another tag, kept for the data path.
    deferred: u64,
    deferred_ocs: [u8; 64],
    /// The device-management request in flight: the descriptor address
    /// its CQE names (before UFSHCI 4.1).
    dev_ucd: Option<u64>,
    /// Its completion, when the data path read it off the CQ first.
    dev_done: Option<u8>,
    /// Clear any cleanup CQE before reusing the device command UCD.
    cleared_dev: bool,
    running: bool,
}

/// One CQE as this queue sees it.
enum Popped {
    /// A data-path tag (index) and its OCS.
    Data(u32, u8),
    /// The device-management request (its OCS is stashed in `dev_done`).
    Dev,
    /// An entry naming nothing outstanding.
    Stray,
}

impl<M: Mmio, D: DmaBuffer> HwQueue<M, D> {
    /// Assemble a queue over caller memory: `sq` and `cq` of
    /// [`McqConfig::sq_bytes`]/[`cq_bytes`](McqConfig::cq_bytes) (1 KiB
    /// aligned), `ucds` of [`McqConfig::ucd_bytes`] (128-byte aligned).
    /// Writes nothing.
    pub fn new(cfg: McqConfig, mmio: M, sq: D, cq: D, ucds: D) -> Result<Self, Error> {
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
        let all: TagSet<u64> = TagSet::with_count(u32::from(cfg.depth));
        Ok(Self {
            cfg,
            mmio,
            sq,
            cq,
            cq_head: 0,
            ucds,
            ice: None,
            slots: qcom_ice::keys::Slots::external(),
            tags: TagSet::with_usable(all.usable() & !1),
            issued: 0,
            luns: [0; 64],
            deferred: 0,
            deferred_ocs: [0; 64],
            dev_ucd: None,
            dev_done: None,
            cleared_dev: false,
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
    pub fn ucds(&self) -> &UcdPool<D> {
        &self.ucds
    }
    /// The register region.
    #[inline(always)]
    pub fn mmio(&self) -> &M {
        &self.mmio
    }
    /// The CQ and command descriptor buffers, mutably: a benchmark's or
    /// test's stand-in for the controller posts CQEs and responses through
    /// these.
    pub fn buffers_mut(&mut self) -> (&mut D, &mut UcdPool<D>) {
        (&mut self.cq, &mut self.ucds)
    }
    /// The SQ, CQ and command descriptor memory back (after the controller
    /// was stopped).
    pub fn into_buffers(self) -> (D, D, D) {
        (self.sq.into_buffer(), self.cq, self.ucds.into_buffer())
    }

    #[inline(always)]
    fn reg(off: usize, r: Reg<u32>) -> Reg<u32> {
        Reg::new(off + r.offset)
    }

    /// Program the queue (`ufshcd_mcq_make_queues_operational()`, one
    /// iteration): SQ/CQ base addresses, the four doorbell / interrupt
    /// status address offsets, indices back to 0, `CQIE`, then `CQATTR`
    /// and `SQATTR` with the enable bit.
    pub fn make_operational<B: Barrier + ?Sized>(&mut self, b: &B) {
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
        self.dev_ucd = None;
        self.dev_done = None;
        self.cleared_dev = false;
        let len = self.cfg.cq_bytes();
        self.cq.zero(0, len);
        self.cq.sync_for_device(0, len);
        // The zeroed CQ is the device's once the queue is enabled below:
        // order it before those register writes (Linux's writel() does).
        b.fence(Fence::DmaWrite);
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
        self.slots.reset();
        self.running = false;
    }

    /// Issue a SCSI command (as [`TransferList::issue`](crate::list::TransferList::issue)).
    #[inline]
    pub fn issue<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        lun: u8,
        cmd: &scsi::Command,
        priority: bool,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let dir = DataDirection::from_scsi(cmd.direction);
        let mut flags = dir.upiu_flags();
        if priority {
            flags |= upiu::flags::CP;
        }
        let u = upiu::command(lun, tag.0, flags, cmd.data_len, cmd.cdb.as_bytes());
        self.issue_upiu(b, tag, &u, &[], dir, segments)
    }

    // The index of a reserved tag that can be issued now.
    #[inline(always)]
    fn submission(&self, tag: Tag) -> Result<u32, IssueError> {
        let i = self.index(tag).ok_or(IssueError::TagOutOfRange)?;
        if !self.tags.is_reserved(i as u8) {
            return Err(IssueError::NotReserved);
        }
        if self.issued & (1 << i) != 0 {
            return Err(IssueError::TagBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        Ok(i)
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

    /// Read the CQE at the head and advance.
    #[inline(always)]
    fn pop_cqe(&mut self) -> Popped {
        let off = self.cq_head as usize * CQE_SIZE;
        self.cq.sync_for_cpu(off, CQE_SIZE);
        let cqe = CqEntry::read(&DmaBytes(&self.cq), off);
        self.cq_head += 1;
        if self.cq_head == self.cfg.entries() {
            self.cq_head = 0;
        }
        if let Some(ucd) = self.dev_ucd {
            let dev = if self.cfg.tag_in_cqe {
                cqe.task_tag == self.cfg.base
            } else {
                cqe.ucd_base() == ucd
            };
            if dev {
                self.dev_ucd = None;
                self.dev_done = Some(cqe.ocs());
                return Popped::Dev;
            }
        }
        match cqe_index(
            &cqe,
            self.cfg.tag_in_cqe,
            self.cfg.base,
            self.cfg.depth,
            self.ucds.addr(0).0,
            self.ucds.ucd_size(),
        ) {
            Some(i) if self.issued & (1 << i) != 0 => Popped::Data(i, cqe.ocs()),
            _ => Popped::Stray,
        }
    }

    #[inline(always)]
    fn defer(&mut self, i: u32, ocs: u8) {
        self.deferred |= 1 << i;
        self.deferred_ocs[i as usize] = ocs;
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
    pub fn completions<B: Barrier + ?Sized>(&mut self, b: &B) -> Completions<'_, M, D> {
        let tail = self.cq_tail().unwrap_or(self.cq_head);
        if tail != self.cq_head || self.deferred != 0 {
            b.fence(Fence::DmaRead);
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
        self.tags.release_mask(bit);
        self.deferred &= !bit;
    }

    /// Wait for `SQRTS` & `bits` to read `want` (`ufshcd_mcq_sq_stop()`,
    /// `_start()`, `ufshcd_mcq_sq_cleanup()`).
    async fn wait_sqrts<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        what: Wait,
        bound: hw::Bound,
        bits: u32,
        want: bool,
    ) -> Result<(), Error> {
        let r = Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQRTS);
        let m = &self.mmio;
        wait::until(hal, what, bound, || {
            let v = m.read(r);
            if v == u32::MAX {
                return Some(Err(Error::Gone));
            }
            ((v & bits != 0) == want).then_some(Ok(()))
        })
        .await?
    }

    async fn sq_run_state<H: Sleep + Diag + ?Sized>(
        &self,
        hal: &H,
        timeouts: &Timeouts,
        cmd: u32,
        want_stopped: bool,
    ) -> Result<(), Error> {
        let sqd = self.cfg.regs.sqd;
        self.mmio.write(Self::reg(sqd, mcq_opr::REG_SQRTC), cmd);
        let what = Wait::SqRunState { queue: self.cfg.id };
        self.wait_sqrts(hal, what, timeouts.mcq, mcq_opr::SQ_STS, want_stopped)
            .await
    }

    // ufshcd_mcq_sqe_search: the stopped queue cannot fetch an
    // entry while its command type changes. Ignore old nullified
    // entries when a tag has been reused before another SQ fetch.
    fn nullify_stopped<B: Barrier + ?Sized>(&mut self, b: &B, ucd: u64) -> Result<bool, Error> {
        use crate::wire::utrd::{UTP_CMD_TYPE_NULLIFIED, Utrd};
        let head = self
            .mmio
            .read(Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQHP));
        if head == u32::MAX {
            return Err(Error::Gone);
        }
        let mut i = head / UTRD_SIZE as u32;
        if !head.is_multiple_of(UTRD_SIZE as u32)
            || (i + self.sq.size() - self.sq.head().0) % self.sq.size() > self.sq.len()
            || !self.sq.set_head(i)
        {
            return Err(Fault::SqHead(head).into());
        }
        b.fence(Fence::DmaRead);
        while i != self.sq.tail().0 {
            let slot = hw::ring::Slot(i);
            let off = self.sq.offset(slot);
            let mut data = [0u8; UTRD_SIZE];
            self.sq.buffer().sync_for_cpu(off, UTRD_SIZE);
            self.sq.buffer().read_bytes(off, &mut data);
            let descriptor = Utrd::decode(&data);
            if descriptor.header.command_type != UTP_CMD_TYPE_NULLIFIED
                && descriptor.ucd_base & !0x7f == ucd
            {
                data[3] = (data[3] & 0x0f) | (UTP_CMD_TYPE_NULLIFIED << 4);
                self.sq.write(slot, &data);
                b.fence(Fence::DmaWrite);
                return Ok(true);
            }
            i = (i + 1) % self.sq.size();
        }
        Ok(false)
    }

    // Hardware can post an ABORTED CQE during SQ cleanup. Consume it
    // before associating the same tag or UCD address with the next
    // device request. Other commands retain their completions.
    fn drain_after_clear<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<(), IssueError> {
        let tail = self.cq_tail().ok_or(IssueError::NotRunning)?;
        if tail != self.cq_head {
            b.fence(Fence::DmaRead);
            while self.cq_head != tail {
                if let Popped::Data(i, o) = self.pop_cqe() {
                    self.defer(i, o);
                }
            }
            self.ring_cq_head();
        }
        self.cleared_dev = false;
        Ok(())
    }

    /// Put `utrd` in the SQ and ring the tail doorbell.
    #[inline(always)]
    fn push<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        utrd: &[u8; UTRD_SIZE],
    ) -> Result<(), IssueError> {
        if self.sq.is_full() {
            // At most `depth` requests are outstanding in a ring of
            // `depth + 1`, so a full ring only means the head is stale.
            let h = self
                .mmio
                .read(Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQHP))
                / UTRD_SIZE as u32;
            // A head out of range leaves the ring full; the push below fails.
            if !self.sq.set_head(h) {
                return Err(IssueError::NotRunning);
            }
        }
        if self.sq.push(utrd).is_none() {
            return Err(IssueError::TagBusy);
        }
        // ufshcd_inc_sq_tail(): writel(sq_tail_slot * sizeof(utrd), mcq_sq_tail).
        let tail = self.sq.tail().0 * UTRD_SIZE as u32;
        let m = &self.mmio;
        let r = Self::reg(self.cfg.regs.sqd, mcq_opr::REG_SQTP);
        self.sq.ring_doorbell_with(b, || m.write(r, tail));
        Ok(())
    }
}

impl<M: Mmio, D: DmaBuffer> Queue for HwQueue<M, D> {
    #[inline]
    fn tags(&self) -> core::ops::Range<u16> {
        u16::from(self.cfg.base)..u16::from(self.cfg.base) + u16::from(self.cfg.depth)
    }

    #[inline(always)]
    fn dev_tag(&self) -> Tag {
        Tag(self.cfg.base)
    }

    #[inline(always)]
    fn reserve(&mut self) -> Option<Tag> {
        self.tags.reserve().map(|i| Tag(self.cfg.base + i))
    }

    #[inline(always)]
    fn release(&mut self, tag: Tag) {
        if let Some(i) = self.index(tag).filter(|&i| i != 0) {
            self.forget(1 << i);
        }
    }

    #[inline]
    fn issue_upiu<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        tag: Tag,
        upiu: &RequestUpiu,
        data: &[u8],
        dir: DataDirection,
        segments: &[Segment],
    ) -> Result<(), IssueError> {
        let i = self.submission(tag)?;
        let prdt = self.ucds.prepare(i, upiu, data, segments)?;
        let utrd = self.ucds.utrd(i, dir, self.cfg.interrupt, prdt);
        self.push(b, &utrd)?;
        self.luns[i as usize] = upiu[2];
        self.issued |= 1 << i;
        Ok(())
    }

    fn take<B: Barrier + ?Sized>(&mut self, b: &B, tag: Tag) -> Option<Completion> {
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
        b.fence(Fence::DmaRead);
        let mut found = None;
        while self.cq_head != tail {
            if let Popped::Data(j, ocs) = self.pop_cqe() {
                if j == i {
                    found = Some(self.completion(i, ocs));
                    self.forget(bit);
                    break;
                }
                self.defer(j, ocs);
            }
        }
        self.ring_cq_head();
        found
    }

    #[inline]
    fn lun(&self, tag: Tag) -> u8 {
        self.index(tag).map_or(0, |i| self.luns[i as usize])
    }

    #[inline]
    fn outstanding(&self) -> Tags {
        Tags {
            base: self.cfg.base,
            mask: self.issued,
        }
    }

    async fn try_nullify<H: Sleep + Diag + Barrier + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> Result<bool, Error> {
        let Some(i) = self.index(tag) else {
            return Err(IssueError::TagOutOfRange.into());
        };
        let ucd = if i == 0 {
            let Some(addr) = self.dev_ucd else {
                return Ok(false);
            };
            addr
        } else {
            if self.issued & (1 << i) == 0 {
                return Ok(false);
            }
            self.ucds.addr(i).0
        };
        if self.cfg.quirks.contains(Quirks::MCQ_BROKEN_RTC) {
            return Ok(false);
        }
        self.sq_run_state(hal, timeouts, mcq_opr::SQ_STOP, true)
            .await?;
        let found = self.nullify_stopped(hal, ucd);
        if found == Err(Error::Gone) {
            return found;
        }
        self.sq_run_state(hal, timeouts, mcq_opr::SQ_START, false)
            .await?;
        if found == Ok(true) && i == 0 {
            self.dev_ucd = None;
            self.dev_done = None;
        }
        found
    }

    /// `ufshcd_mcq_sq_cleanup()`: stop the SQ, write the nexus
    /// (`lun << 8 | tag`) to `SQCTI`, set `SQ_ICU`, wait for `SQRTS.CUS`,
    /// start the SQ again. The tag stays outstanding until the cleanup's
    /// completion entry is consumed or the tag is released.
    async fn clear<H: Sleep + Diag + ?Sized>(
        &mut self,
        hal: &H,
        timeouts: &Timeouts,
        tag: Tag,
    ) -> Result<(), Error> {
        if self.index(tag).is_none() {
            return Ok(());
        }
        let what = Wait::SqCleanup { queue: self.cfg.id };
        if self.cfg.quirks.contains(Quirks::MCQ_BROKEN_RTC) {
            return Err(Error::Timeout {
                waiting_for: what,
                timeout: hw::Timeout::new(core::time::Duration::ZERO),
            });
        }
        self.sq_run_state(hal, timeouts, mcq_opr::SQ_STOP, true)
            .await?;
        let sqd = self.cfg.regs.sqd;
        let lun = if tag == self.dev_tag() {
            0
        } else {
            self.lun(tag)
        };
        let nexus = (u32::from(lun) << 8) | u32::from(tag.0);
        self.mmio.write(Self::reg(sqd, mcq_opr::REG_SQCTI), nexus);
        let rtc = self.mmio.read(Self::reg(sqd, mcq_opr::REG_SQRTC));
        self.mmio
            .write(Self::reg(sqd, mcq_opr::REG_SQRTC), rtc | mcq_opr::SQ_ICU);
        let r = self
            .wait_sqrts(hal, what, timeouts.mcq, mcq_opr::SQ_CUS, true)
            .await;
        let s = self
            .sq_run_state(hal, timeouts, mcq_opr::SQ_START, false)
            .await;
        s?;
        r?;
        if tag == self.dev_tag() {
            self.dev_ucd = None;
            self.dev_done = None;
            self.cleared_dev = true;
        }
        Ok(())
    }

    #[inline]
    fn abort_all(&mut self) -> Tags {
        let m = self.issued | self.deferred;
        self.forget(m);
        self.dev_ucd = None;
        self.dev_done = None;
        self.cleared_dev = false;
        Tags {
            base: self.cfg.base,
            mask: m,
        }
    }

    fn submit_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
        upiu: &RequestUpiu,
        data: &[u8],
    ) -> Result<Tag, IssueError> {
        if self.dev_ucd.is_some() || self.dev_done.is_some() {
            return Err(IssueError::TagBusy);
        }
        if !self.running {
            return Err(IssueError::NotRunning);
        }
        if self.cleared_dev {
            self.drain_after_clear(b)?;
        }
        let tag = self.dev_tag();
        let utrd = slot.prepare(tag, upiu, data, self.cfg.interrupt)?;
        if let Err(e) = self.push(b, &utrd) {
            slot.forget();
            return Err(e);
        }
        self.dev_ucd = Some(slot.addr().0);
        Ok(tag)
    }

    fn take_dev<B: Barrier + ?Sized, D2: DmaBuffer>(
        &mut self,
        b: &B,
        slot: &mut DevCmdSlot<D2>,
    ) -> Option<Completion> {
        if self.dev_done.is_none() && self.dev_ucd.is_some() {
            let tail = self.cq_tail()?;
            if tail != self.cq_head {
                b.fence(Fence::DmaRead);
                while self.cq_head != tail && self.dev_done.is_none() {
                    if let Popped::Data(j, ocs) = self.pop_cqe() {
                        self.defer(j, ocs);
                    }
                }
                self.ring_cq_head();
            }
        }
        let ocs = self.dev_done.take()?;
        slot.finish(ocs)
    }
}

/// Iterator over a hardware queue's completions; see [`HwQueue::completions`].
pub struct Completions<'a, M: Mmio, D: DmaBuffer> {
    q: &'a mut HwQueue<M, D>,
    tail: u32,
    moved: bool,
}

impl<M: Mmio, D: DmaBuffer> Iterator for Completions<'_, M, D> {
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
            if let Popped::Data(i, ocs) = q.pop_cqe() {
                let c = q.completion(i, ocs);
                q.forget(1 << i);
                return Some(c);
            }
        }
        None
    }
}

impl<M: Mmio, D: DmaBuffer> Drop for Completions<'_, M, D> {
    fn drop(&mut self) {
        if self.moved {
            // Entries not yet yielded still advance the head: drain them
            // into the deferred set so the doorbell covers them.
            while self.q.cq_head != self.tail {
                if let Popped::Data(i, ocs) = self.q.pop_cqe() {
                    self.q.defer(i, ocs);
                }
            }
            self.q.ring_cq_head();
        }
    }
}
