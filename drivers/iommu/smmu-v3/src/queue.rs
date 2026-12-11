//! The command queue and the event queue over caller memory (IHI 0070
//! §3.5, §4, §7; Linux `struct arm_smmu_queue`, `arm_smmu_init_one_queue()`,
//! `__arm_smmu_cmdq_issue_cmdlist()`, `__arm_smmu_cmdq_poll_until_consumed()`,
//! `__arm_smmu_cmdq_skip_err()`, `queue_remove_raw()`,
//! `queue_sync_prod_in()`, `queue_sync_cons_ovf()`).
//!
//! ## The command channel
//!
//! [`CmdQueue::submit`] writes commands (and optionally a `CMD_SYNC`),
//! fences, and moves `CMDQ_PROD`; it never waits and returns a [`Ticket`]
//! for the sync. [`CmdQueue::poll`] reads `CMDQ_CONS` once and says
//! whether the SMMU has consumed the ticket's `CMD_SYNC` (so every command
//! before it has completed); if the SMMU reported a command error it
//! rewrites the failed command as a `CMD_SYNC` and acknowledges
//! `GERROR.CMDQ_ERR` (Linux's GERROR handler does this from the interrupt;
//! here the waiter does it, so a polled system recovers too).
//! [`CmdQueue::issue`] is the `async` convenience: submit, poll under
//! [`Timeouts::sync`](crate::Timeouts::sync).
//!
//! Linux's queue is shared lock-free by every CPU (the `valid_map`,
//! `owner_prod` and the shared/exclusive `cmdq->lock`). Here it is a value:
//! the caller serialises submitters however it likes, and the lock-free
//! protocol is not needed.
//!
//! ## Memory ordering
//!
//! * `submit` writes the entries, `sync_for_device`s them and issues
//!   [`Fence::DmaWrite`] before the `CMDQ_PROD` write (Linux: "There is a
//!   dma_wmb() before publishing any commands to the queue. This can be
//!   relied upon to order prior writes to data structures in memory (such
//!   as a CD or an STE) before the command").
//! * [`EventQueue::pop`] reads `EVTQ_PROD`, issues [`Fence::DmaRead`] (the
//!   non-relaxed `readl()` of `queue_sync_prod_in()`), `sync_for_cpu`s the
//!   record, reads it, and issues [`Fence::Full`] before handing the slot
//!   back through `EVTQ_CONS` (`queue_sync_cons_out()`'s `__iomb()`).

use core::task::Poll;

use hw::{Barrier, Bound, Diag, DmaBuffer, Fence, Mmio, Sleep, wait};

use crate::caps::{Caps, Features};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::quirks::Options;
use crate::regs::{
    ARM_SMMU_CMDQ_CONS, ARM_SMMU_CMDQ_PROD, ARM_SMMU_GERROR, ARM_SMMU_GERRORN, CMDQ_CONS_ERR_MASK,
    CMDQ_CONS_ERR_SHIFT, CMDQ_ERR_CERROR_ABT_IDX, CMDQ_ERR_CERROR_ATC_INV_IDX,
    CMDQ_ERR_CERROR_NONE_IDX, Gerror, Q_BASE_ADDR_MASK, Q_BASE_LOG2SIZE, Q_BASE_RWA, evtq_cons,
    evtq_prod,
};
use crate::wire::Cmd;
use crate::wire::cmd::{CMDQ_ENT_SZ_SHIFT, SyncCs};
use crate::wire::event::{EVTQ_ENT_DWORDS, EVTQ_ENT_SZ_SHIFT, Event};
use crate::wire::queue::Queue;
use crate::wire::tlbi::{Request, Tlbi};

/// The smallest queue the SMMU accepts in bytes (the base address
/// alignment floor: `Q_BASE_ADDR_MASK` starts at bit 5).
pub const MIN_QUEUE_ALIGN: u64 = 32;

/// The `Q_BASE` value for a queue of `2^shift` entries at `addr`
/// (`arm_smmu_init_one_queue()`).
#[inline]
#[must_use]
pub const fn q_base(addr: u64, shift: u8) -> u64 {
    Q_BASE_RWA | (addr & Q_BASE_ADDR_MASK) | (shift as u64 & Q_BASE_LOG2SIZE)
}

/// The largest queue (log2 entries) of `1 << ent_shift`-byte entries that
/// fits `len` bytes and the hardware's `hw_shift`.
#[inline]
#[must_use]
pub const fn fit_shift(len: usize, ent_shift: u8, hw_shift: u8) -> Option<u8> {
    let entries = len >> ent_shift;
    if entries == 0 {
        return None;
    }
    let fit = (usize::BITS - 1 - entries.leading_zeros()) as u8;
    Some(if fit < hw_shift { fit } else { hw_shift })
}

/// Check a queue buffer: it must hold `2^shift` entries and be aligned to
/// its size (at least 32 bytes) (`WARN_ON(q->base_dma & (qsz - 1))`).
fn check_queue_buf<D: DmaBuffer>(buf: &D, ent_shift: u8, hw_shift: u8) -> Result<Queue> {
    let Some(shift) = fit_shift(buf.len(), ent_shift, hw_shift) else {
        return Err(Invalid::BufferTooSmall {
            need: 1 << ent_shift,
            have: buf.len(),
        }
        .into());
    };
    let q = Queue::new(shift).ok_or(Invalid::QueueShift { shift })?;
    let size = (1u64 << shift << ent_shift).max(MIN_QUEUE_ALIGN);
    if !buf.bus_addr().is_aligned(size) {
        return Err(Invalid::BufferMisaligned { align: size }.into());
    }
    Ok(q)
}

/// A `CMD_SYNC` in flight: the queue position of the sync.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "poll the ticket to know the commands completed"]
pub struct Ticket {
    prod: u32,
}

impl Ticket {
    /// The queue position of the `CMD_SYNC`.
    #[must_use]
    pub const fn position(self) -> u32 {
        self.prod
    }
}

/// A command the SMMU refused (`CMDQ_CONS.ERR`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CmdError {
    /// The failed command's opcode.
    pub opcode: u8,
    /// `CERROR` (`CMDQ_ERR_CERROR_*_IDX`).
    pub cerror: u8,
}

/// What a command queue's indices are (for moving it between contexts).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CmdQueueState {
    /// The producer position (wrap flag and index).
    pub prod: u32,
    /// The last consumer position read.
    pub cons: u32,
}

/// The command queue: entries in caller memory, `CMDQ_PROD`/`CMDQ_CONS`
/// through `M`.
#[derive(Debug)]
pub struct CmdQueue<M, D> {
    regs: M,
    buf: D,
    q: Queue,
    prod: u32,
    cons: u32,
    error: Option<CmdError>,
    sync: Bound,
    range_inv: bool,
    repeat: bool,
}

impl<M: Mmio, D: DmaBuffer> CmdQueue<M, D> {
    /// A command queue over `buf`: as many entries as fit (a power of two,
    /// at most `2^IDR1.CMDQS`), aligned to its size. `sync` bounds each
    /// [`issue`](Self::issue) ([`Timeouts::sync`](crate::Timeouts::sync)).
    /// Touches no register.
    pub fn new(regs: M, buf: D, caps: &Caps, sync: Bound) -> Result<Self> {
        let q = check_queue_buf(&buf, CMDQ_ENT_SZ_SHIFT, caps.cmdq_shift)?;
        if q.entries() < 2 {
            // One command and its CMD_SYNC must fit.
            return Err(Invalid::QueueShift { shift: q.shift() }.into());
        }
        Ok(Self {
            regs,
            buf,
            q,
            prod: 0,
            cons: 0,
            error: None,
            sync,
            range_inv: caps.features.contains(Features::RANGE_INV),
            repeat: caps.options.contains(Options::REPEAT_TLBI_CFGI),
        })
    }

    /// The `CMDQ_BASE` value.
    #[must_use]
    pub fn q_base(&self) -> u64 {
        q_base(self.buf.bus_addr().0, self.q.shift())
    }

    /// Entries.
    #[must_use]
    pub const fn entries(&self) -> u32 {
        self.q.entries()
    }

    /// The producer position the next command goes to.
    #[must_use]
    pub const fn prod(&self) -> u32 {
        self.prod
    }

    /// The indices, for [`restore`](Self::restore).
    #[must_use]
    pub const fn state(&self) -> CmdQueueState {
        CmdQueueState {
            prod: self.prod,
            cons: self.cons,
        }
    }

    /// Rebuild a queue around memory that holds a live queue, from its
    /// reported [`state`](Self::state). `false` (and an empty queue at
    /// position 0) if the positions are not ones this geometry can hold or
    /// the consumer is ahead of the producer.
    pub fn restore(&mut self, s: CmdQueueState) -> bool {
        let q = self.q;
        let ok = q.is_position(s.prod)
            && q.is_position(s.cons)
            && q.len(q.pos(s.prod), q.pos(s.cons)) <= q.entries();
        if ok {
            self.prod = q.pos(s.prod);
            self.cons = q.pos(s.cons);
        } else {
            self.prod = 0;
            self.cons = 0;
        }
        ok
    }

    /// Empty at the current producer position: what
    /// [`Controller::enable`](crate::Controller::enable) programs.
    pub(crate) fn reset_to_prod(&mut self) {
        self.cons = self.prod;
        self.error = None;
    }

    /// Write `cmds` (and a `CMD_SYNC` when `sync`) and publish them with
    /// one `CMDQ_PROD` write. Never waits: `CMDQ_CONS` is re-read once if
    /// the queue looks full, and [`Fault::CmdqFull`] returned if it is.
    /// Returns the sync's [`Ticket`] when `sync`.
    pub fn submit<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        cmds: impl ExactSizeIterator<Item = Cmd>,
        sync: bool,
    ) -> Result<Option<Ticket>> {
        let n = cmds.len() as u32 + u32::from(sync);
        if n == 0 {
            return Ok(None);
        }
        if n > self.q.entries() {
            return Err(Invalid::TooManyCommands { n }.into());
        }
        if !self.q.has_space(self.prod, self.cons, n) {
            self.read_cons()?;
            if !self.q.has_space(self.prod, self.cons, n) {
                return Err(Fault::CmdqFull.into());
            }
        }
        let start = self.prod;
        let mut p = start;
        for c in cmds {
            self.write_entry(p, &c);
            p = self.q.inc(p, 1);
        }
        let ticket = if sync {
            // Polled completion: CS = SEV, as Linux without MSI polling.
            self.write_entry(p, &Cmd::sync(SyncCs::Sev, 0));
            let t = Ticket { prod: p };
            p = self.q.inc(p, 1);
            Some(t)
        } else {
            None
        };
        b.fence(Fence::DmaWrite);
        self.prod = p;
        self.regs.write(ARM_SMMU_CMDQ_PROD, self.prod);
        Ok(ticket)
    }

    fn write_entry(&mut self, p: u32, c: &Cmd) {
        let off = self.q.offset(p, CMDQ_ENT_SZ_SHIFT);
        self.buf.write_bytes(off, &c.to_bytes());
        self.buf.sync_for_device(off, 1 << CMDQ_ENT_SZ_SHIFT);
    }

    /// Read `CMDQ_CONS` into the shadow; `Gone` on all ones.
    fn read_cons(&mut self) -> Result<u32> {
        let raw = self.regs.read(ARM_SMMU_CMDQ_CONS);
        if raw == u32::MAX {
            return Err(Error::Gone);
        }
        self.cons = self.q.pos(raw);
        Ok(raw)
    }

    /// Has the SMMU consumed the ticket's `CMD_SYNC`? One `CMDQ_CONS`
    /// read; when not yet, one `GERROR`/`GERRORN` read to notice a command
    /// error, which is then skipped ([`skip_err`](Self::skip_err)). Ready
    /// with [`Fault::Command`] when a command before the sync failed.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Poll<Result<()>> {
        if let Err(e) = self.read_cons() {
            return Poll::Ready(Err(e));
        }
        if self.q.consumed(self.cons, t.prod) {
            return Poll::Ready(match self.error.take() {
                Some(CmdError { opcode, cerror }) => Err(Fault::Command { opcode, cerror }.into()),
                None => Ok(()),
            });
        }
        let gerror = self.regs.read(ARM_SMMU_GERROR);
        let gerrorn = self.regs.read(ARM_SMMU_GERRORN);
        if gerror.raw() == u32::MAX {
            return Poll::Ready(Err(Error::Gone));
        }
        if (gerror.raw() ^ gerrorn.raw()) & Gerror(0).with(Gerror::CMDQ_ERR, 1).raw() != 0 {
            match self.skip_err(b) {
                Ok(Some(e)) => self.error = Some(e),
                Ok(None) => {}
                Err(e) => return Poll::Ready(Err(e)),
            }
        }
        Poll::Pending
    }

    /// `__arm_smmu_cmdq_skip_err()` then acknowledge `GERROR.CMDQ_ERR`:
    /// an illegal command (or an unknown `CERROR`) is rewritten in place as
    /// a `CMD_SYNC` and returned; a fetch abort is retried, an ATC
    /// invalidation timeout re-runs its sync, "no error" does nothing.
    pub fn skip_err<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<CmdError>> {
        let cons = self.read_cons()?;
        let idx = (cons >> CMDQ_CONS_ERR_SHIFT) & CMDQ_CONS_ERR_MASK;
        let failed = match idx {
            CMDQ_ERR_CERROR_NONE_IDX | CMDQ_ERR_CERROR_ABT_IDX | CMDQ_ERR_CERROR_ATC_INV_IDX => {
                None
            }
            _ => {
                let off = self.q.offset(cons, CMDQ_ENT_SZ_SHIFT);
                self.buf.sync_for_cpu(off, 1 << CMDQ_ENT_SZ_SHIFT);
                let mut raw = [0u8; 16];
                self.buf.read_bytes(off, &mut raw);
                let opcode = Cmd::from_bytes(&raw).opcode();
                // "Convert the erroneous command into a CMD_SYNC"
                self.write_entry(cons, &Cmd::sync(SyncCs::Sev, 0));
                b.fence(Fence::DmaWrite);
                Some(CmdError {
                    opcode,
                    cerror: idx as u8,
                })
            }
        };
        // Acknowledge only our bit: GERRORN is a toggle per error.
        let n = self.regs.read(ARM_SMMU_GERRORN);
        self.regs.write(
            ARM_SMMU_GERRORN,
            Gerror(n.raw() ^ Gerror(0).with(Gerror::CMDQ_ERR, 1).raw()),
        );
        Ok(failed)
    }

    /// Submit `cmds` with a `CMD_SYNC` and wait until the SMMU has
    /// consumed it (`arm_smmu_cmdq_issue_cmdlist(.., sync = true)`):
    /// waits for room first if the queue is full, then for the sync, each
    /// under [`Timeouts::sync`](crate::Timeouts::sync). On the Tegra264
    /// erratum a `CFGI_*`/`TLBI_*` list is issued twice.
    pub async fn issue<H, I>(&mut self, hal: &H, cmds: I) -> Result<()>
    where
        H: Sleep + Diag + Barrier + ?Sized,
        I: IntoIterator<Item = Cmd>,
        I::IntoIter: ExactSizeIterator + Clone,
    {
        let cmds = cmds.into_iter();
        let repeat = self.repeat && cmds.clone().next().is_some_and(|c| c.is_cfgi_or_tlbi());
        self.issue_once(hal, cmds.clone()).await?;
        if repeat {
            self.issue_once(hal, cmds).await?;
        }
        Ok(())
    }

    async fn issue_once<H, I>(&mut self, hal: &H, cmds: I) -> Result<()>
    where
        H: Sleep + Diag + Barrier + ?Sized,
        I: ExactSizeIterator<Item = Cmd> + Clone,
    {
        let need = cmds.len() as u32 + 1;
        let ticket = match self.submit(hal, cmds.clone(), true) {
            Ok(t) => t,
            Err(Error::Device(Fault::CmdqFull)) => {
                // arm_smmu_cmdq_poll_until_not_full()
                let q = self.q;
                wait::until(hal, Wait::CmdqSpace { need }, self.sync, || {
                    match self.read_cons() {
                        Err(e) => Some(Err(e)),
                        Ok(_) => q.has_space(self.prod, self.cons, need).then_some(Ok(())),
                    }
                })
                .await??;
                self.submit(hal, cmds, true)?
            }
            Err(e) => return Err(e),
        };
        let Some(ticket) = ticket else {
            return Ok(());
        };
        wait::until(hal, Wait::CmdSync, self.sync, || {
            match self.poll(hal, ticket) {
                Poll::Ready(r) => Some(r),
                Poll::Pending => None,
            }
        })
        .await?
    }

    /// Invalidate the TLB entries `req` names and wait for it
    /// (`arm_smmu_domain_tlbi()` for a stage-1 ASID): range commands with
    /// `IDR3.RIL`, one per leaf otherwise, the whole ASID past Linux's
    /// limits; then a `CMD_SYNC`. Long per-leaf lists go out in batches
    /// that fit the queue.
    pub async fn invalidate<H>(&mut self, hal: &H, req: &Request) -> Result<()>
    where
        H: Sleep + Diag + Barrier + ?Sized,
    {
        let plan = Tlbi::plan(req, self.range_inv);
        let batch = (self.q.entries() - 1) as usize;
        let mut i = 0;
        while i < plan.len() {
            let end = (i + batch).min(plan.len());
            self.issue(hal, (i..end).map(|k| plan.get(k))).await?;
            i = end;
        }
        Ok(())
    }

    /// The queue memory.
    pub fn buffer(&self) -> &D {
        &self.buf
    }

    /// Give the register handle and the memory back.
    pub fn into_parts(self) -> (M, D) {
        (self.regs, self.buf)
    }

    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

/// The event queue: records the SMMU writes to caller memory,
/// `EVTQ_PROD`/`EVTQ_CONS` through `M` (page 1).
#[derive(Debug)]
pub struct EventQueue<M, D> {
    regs: M,
    buf: D,
    q: Queue,
    page1: usize,
    prod: u32,
    cons: u32,
    overflowed: bool,
}

impl<M: Mmio, D: DmaBuffer> EventQueue<M, D> {
    /// An event queue over `buf`: as many 32-byte records as fit (a power
    /// of two, at most `2^IDR1.EVTQS`), aligned to its size.
    pub fn new(regs: M, buf: D, caps: &Caps) -> Result<Self> {
        let q = check_queue_buf(&buf, EVTQ_ENT_SZ_SHIFT, caps.evtq_shift)?;
        Ok(Self {
            regs,
            buf,
            q,
            page1: caps.page1(),
            prod: 0,
            cons: 0,
            overflowed: false,
        })
    }

    /// The `EVTQ_BASE` value.
    #[must_use]
    pub fn q_base(&self) -> u64 {
        q_base(self.buf.bus_addr().0, self.q.shift())
    }

    /// Records.
    #[must_use]
    pub const fn entries(&self) -> u32 {
        self.q.entries()
    }

    /// The consumer position (with its overflow flag).
    #[must_use]
    pub const fn cons(&self) -> u32 {
        self.cons
    }

    /// Empty at position 0: what [`Controller::enable`](crate::Controller::enable)
    /// programs.
    pub(crate) fn reset(&mut self) {
        self.prod = 0;
        self.cons = 0;
        self.overflowed = false;
    }

    /// The register offset of page 1.
    pub(crate) const fn page1(&self) -> usize {
        self.page1
    }

    /// `queue_remove_raw()`: the next record, or `None` when the queue is
    /// empty. Reads `EVTQ_PROD` only when the shadow says empty; notes an
    /// overflow ([`take_overflow`](Self::take_overflow)). Never waits.
    pub fn pop_raw<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
    ) -> Result<Option<[u64; EVTQ_ENT_DWORDS]>> {
        if self.q.is_empty(self.prod, self.cons) {
            let prod = self.regs.read(evtq_prod(self.page1));
            if prod == u32::MAX {
                return Err(Error::Gone);
            }
            // queue_sync_prod_in(): Q_OVF(prod) != Q_OVF(llq.prod)
            if Queue::ovf(prod) != Queue::ovf(self.prod) {
                self.overflowed = true;
            }
            self.prod = Queue::ovf(prod) | self.q.pos(prod);
            if self.q.is_empty(self.prod, self.cons) {
                return Ok(None);
            }
            b.fence(Fence::DmaRead);
        }
        let off = self.q.offset(self.cons, EVTQ_ENT_SZ_SHIFT);
        self.buf.sync_for_cpu(off, 1 << EVTQ_ENT_SZ_SHIFT);
        let mut raw = [0u8; 32];
        self.buf.read_bytes(off, &mut raw);
        self.cons = self.q.inc(self.cons, 1);
        // queue_sync_cons_out(): the record is read before the slot is
        // handed back.
        b.fence(Fence::Full);
        self.regs.write(evtq_cons(self.page1), self.cons);
        Ok(Some(Event::raw_from_bytes(&raw)))
    }

    /// [`pop_raw`](Self::pop_raw), decoded (`arm_smmu_decode_event()`).
    pub fn pop<B: Barrier + ?Sized>(&mut self, b: &B) -> Result<Option<Event>> {
        Ok(self.pop_raw(b)?.map(|r| Event::decode(&r)))
    }

    /// Did the SMMU drop records since the last call ("EVTQ overflow
    /// detected -- events lost")? Acknowledges it by copying the overflow
    /// flag into `EVTQ_CONS` (`queue_sync_cons_ovf()`), so call it once the
    /// queue has been drained.
    pub fn take_overflow(&mut self) -> bool {
        let was = core::mem::take(&mut self.overflowed);
        if Queue::ovf(self.prod) != Queue::ovf(self.cons) {
            self.cons = Queue::ovf(self.prod) | self.q.pos(self.cons);
            self.regs.write(evtq_cons(self.page1), self.cons);
        }
        was
    }

    /// The queue memory.
    pub fn buffer(&self) -> &D {
        &self.buf
    }

    /// Give the register handle and the memory back.
    pub fn into_parts(self) -> (M, D) {
        (self.regs, self.buf)
    }

    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.buf
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn queue_sizes() {
        assert_eq!(fit_shift(4096, 4, 19), Some(8));
        assert_eq!(fit_shift(4096, 4, 5), Some(5));
        assert_eq!(fit_shift(4095, 4, 19), Some(7));
        assert_eq!(fit_shift(8, 4, 19), None);
        assert_eq!(q_base(0x1234_5000, 8), Q_BASE_RWA | 0x1234_5000 | 8);
    }
}
