//! The command buffer (AMD IOMMU specification §3.3.3, §2.4; Linux
//! `iommu.c` `__iommu_queue_command_sync()`, `copy_cmd_to_buffer()`,
//! `iommu_completion_wait()`, `wait_on_sem()`, `amd_iommu_flush_all_caches()`).
//!
//! A host-produced ring of 16-byte commands with a tail register
//! (`MMIO_CMD_TAIL_OFFSET`, a byte offset) and a head the IOMMU reports: a
//! [`hw::DescRing`]. [`CmdBuffer::submit`] writes a [`Flush`]'s commands
//! and a `COMPLETION_WAIT` that stores a sequence number to a semaphore
//! quadword in memory once every command before it has completed, then
//! moves the tail; [`CmdBuffer::poll`] compares the semaphore. One
//! semaphore serves every submission (Linux's `cmd_sem`, a monotonically
//! non-decreasing sequence): completion waits finish in order, so a value
//! at or past a ticket's means that ticket is done.
//!
//! Both primitives are sync and never wait; [`CmdBuffer::invalidate`] is
//! the `async` convenience (Linux `iommu_queue_command()` +
//! `iommu_completion_wait()`), bounded by [`Timeouts`].

use hw::{Barrier, Bound, ConstShift, DescRing, Diag, DmaBuffer, Fence, Mmio, Sleep, wait};

use crate::ctrl::{Timeouts, Unit};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::regs::{
    LogBase, MMIO_CMD_HEAD_OFFSET, MMIO_CMD_TAIL_OFFSET, MMIO_STATUS_OFFSET, PTR_MASK, PTR_SHIFT,
    Status,
};
use crate::wire::cmd::{CMD_SIZE, Cmd};
use crate::wire::inv::Flush;

/// The fewest entries a log or buffer may have (`LEN` = 8).
pub const MIN_ENTRIES: u32 = 256;
/// The most (`LEN` = 15).
pub const MAX_ENTRIES: u32 = 32768;
/// Entries Linux's `__iommu_queue_command_sync()` keeps free beyond the
/// ones it writes (`left <= 0x20` bytes is full).
pub const SLACK: u32 = 2;

/// `log2` of the entries of a 16-byte-entry log in `len` bytes: the
/// largest power of two from 256 to 32768 that fits, or `None` below 4 KiB.
#[must_use]
pub const fn log_len_code(len: usize) -> Option<u8> {
    let entries = len / CMD_SIZE;
    if entries < MIN_ENTRIES as usize {
        return None;
    }
    let lg2 = (usize::BITS - 1 - entries.leading_zeros()) as u8;
    Some(if lg2 > 15 { 15 } else { lg2 })
}

/// Is sequence `seq` complete when the semaphore reads `sem` (Linux
/// `wait_on_sem()`: `(s64)(sem - data) >= 0`)?
#[must_use]
pub const fn seq_done(sem: u64, seq: u64) -> bool {
    sem.wrapping_sub(seq).cast_signed() >= 0
}

/// A submission: what [`CmdBuffer::poll`] checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[must_use = "poll the ticket to know the commands completed"]
pub struct Ticket {
    /// The completion wait's sequence number.
    pub seq: u64,
}

/// A command buffer's indices and sequence, for moving it between
/// contexts ([`CmdBuffer::state`], [`CmdBuffer::from_parts`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CmdBufferState {
    /// Oldest command not known to be fetched.
    pub head: u32,
    /// Tail last written to `CMD_TAIL`.
    pub rung: u32,
    /// Next slot to fill.
    pub tail: u32,
    /// Last sequence number issued.
    pub seq: u64,
}

/// The command buffer: its ring, its semaphore and a register handle for
/// `CMD_HEAD`, `CMD_TAIL` and `STATUS`.
#[derive(Debug)]
pub struct CmdBuffer<M, D> {
    regs: M,
    ring: DescRing<D, ConstShift<4>>,
    sem: D,
    len_code: u8,
    seq: u64,
    timeouts: Timeouts,
}

impl<M: Mmio, D: DmaBuffer> CmdBuffer<M, D> {
    /// A command buffer over `ring` (4 KiB aligned; the largest power of
    /// two from 256 to 32768 entries that fits is used; Linux uses 512,
    /// `CMD_BUFFER_SIZE`) whose completion waits store into the first
    /// quadword of `sem` (8-byte aligned). Touches no register.
    pub fn new(regs: M, ring: D, mut sem: D, timeouts: Timeouts) -> Result<Self> {
        let len_code = log_len_code(ring.len()).ok_or(Invalid::BufferTooSmall {
            need: MIN_ENTRIES as usize * CMD_SIZE,
            have: ring.len(),
        })?;
        if sem.len() < 8 {
            return Err(Invalid::BufferTooSmall {
                need: 8,
                have: sem.len(),
            }
            .into());
        }
        if !sem.bus_addr().is_aligned(8) {
            return Err(Invalid::BufferMisaligned { align: 8 }.into());
        }
        let ring =
            DescRing::new(ring, 1 << len_code, ConstShift::<4>, 4096).map_err(Invalid::from)?;
        sem.write_u64_le(0, 0);
        sem.sync_for_device(0, 8);
        Ok(Self {
            regs,
            ring,
            sem,
            len_code,
            seq: 0,
            timeouts,
        })
    }

    /// The `MMIO_CMD_BUF_OFFSET` value (`iommu_enable_command_buffer()`).
    #[must_use]
    pub fn base_register(&self) -> LogBase {
        LogBase(self.ring.bus_addr().0 & !0xfff).with(LogBase::LEN, u64::from(self.len_code))
    }
    /// Number of command slots.
    #[must_use]
    pub const fn size(&self) -> u32 {
        self.ring.size()
    }
    /// The sequence number of the last completion wait issued.
    #[must_use]
    pub const fn seq(&self) -> u64 {
        self.seq
    }
    /// Indices back to 0 (the IOMMU's head and tail were written 0 with
    /// the command buffer off: Linux `amd_iommu_reset_cmd_buffer()`). The
    /// sequence carries on.
    pub fn reset(&mut self) {
        self.ring.reset();
    }

    /// The indices and sequence.
    #[must_use]
    pub fn state(&self) -> CmdBufferState {
        CmdBufferState {
            head: self.ring.head().0,
            rung: self.ring.rung_tail().0,
            tail: self.ring.tail().0,
            seq: self.seq,
        }
    }

    /// Rebuild a command buffer from its buffers and a [`state`](Self::state).
    pub fn from_parts(
        regs: M,
        ring: D,
        sem: D,
        timeouts: Timeouts,
        state: CmdBufferState,
    ) -> Result<Self> {
        let len_code = log_len_code(ring.len()).ok_or(Invalid::QueueState)?;
        let mut ring =
            DescRing::new(ring, 1 << len_code, ConstShift::<4>, 4096).map_err(Invalid::from)?;
        if sem.len() < 8 || !ring.restore(state.head, state.rung, state.tail) {
            return Err(Invalid::QueueState.into());
        }
        Ok(Self {
            regs,
            ring,
            sem,
            len_code,
            seq: state.seq,
            timeouts,
        })
    }

    /// Give back the ring and semaphore buffers. The command buffer must be
    /// off.
    pub fn into_buffers(self) -> (D, D) {
        (self.ring.into_buffer(), self.sem)
    }

    /// Learn how far the IOMMU has fetched (`CMD_HEAD`).
    fn refresh_head(&mut self) -> Result<()> {
        let head: u32 = self.regs.read(MMIO_CMD_HEAD_OFFSET);
        if head == u32::MAX {
            return Err(Error::Gone);
        }
        // An out-of-range head is a confused IOMMU; the ring stays as it was.
        let _ = self.ring.set_head((head & PTR_MASK) >> PTR_SHIFT);
        Ok(())
    }

    /// Room for `n` commands plus the slack Linux keeps?
    fn has_room(&mut self, n: u32) -> Result<bool> {
        if self.ring.free() >= n + SLACK {
            return Ok(true);
        }
        self.refresh_head()?;
        Ok(self.ring.free() >= n + SLACK)
    }

    fn ring_tail<B: Barrier + ?Sized>(&mut self, b: &B) {
        let tail = self.ring.tail().0 << PTR_SHIFT;
        let regs = &self.regs;
        self.ring
            .ring_doorbell_with(b, || regs.write(MMIO_CMD_TAIL_OFFSET, tail));
    }

    /// Queue `cmds` and a `COMPLETION_WAIT` storing the next sequence
    /// number, and move the tail (a [`Fence::DmaWrite`] first). Never
    /// waits: [`Fault::CommandBufferFull`] if the IOMMU has not fetched
    /// enough to make room (`CMD_HEAD` is read once).
    pub fn submit_cmds<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        cmds: impl ExactSizeIterator<Item = Cmd>,
    ) -> Result<Ticket> {
        let n = cmds.len();
        let need = u32::try_from(n + 1).unwrap_or(u32::MAX);
        if need + SLACK > self.ring.size() - 1 {
            return Err(Invalid::TooManyCommands { n }.into());
        }
        if !self.has_room(need)? {
            return Err(Fault::CommandBufferFull.into());
        }
        for c in cmds {
            let _ = self.ring.push(&c.to_bytes());
        }
        self.seq = self.seq.wrapping_add(1);
        let wait = Cmd::completion_wait(self.sem.bus_addr().0, self.seq);
        let _ = self.ring.push(&wait.to_bytes());
        self.ring_tail(b);
        Ok(Ticket { seq: self.seq })
    }

    /// [`submit_cmds`](Self::submit_cmds) of `flush`'s commands. A flush
    /// with nothing to invalidate still gets a completion wait (a barrier
    /// on everything queued before).
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, flush: &Flush) -> Result<Ticket> {
        let n = flush.command_count();
        self.submit_cmds(b, ExactLen(flush.commands(), n))
    }

    /// Has `t` completed? Reads the semaphore; if not yet, `STATUS`, to
    /// tell a stopped command buffer (`CmdBufRun` clear: an illegal
    /// command or a fetch error, which the event log names) from a slow
    /// one.
    pub fn poll<B: Barrier + ?Sized>(&mut self, b: &B, t: Ticket) -> Result<bool> {
        self.sem.sync_for_cpu(0, 8);
        if seq_done(self.sem.read_u64_le(0), t.seq) {
            b.fence(Fence::DmaRead);
            return Ok(true);
        }
        let status: Status = self.regs.read(MMIO_STATUS_OFFSET);
        if status.is_all_ones() {
            return Err(Error::Gone);
        }
        if !status.is_set(Status::CMDBUF_RUN) {
            let head: u32 = self.regs.read(MMIO_CMD_HEAD_OFFSET);
            if head == u32::MAX {
                return Err(Error::Gone);
            }
            return Err(Fault::CommandBufferStopped {
                head: (head & PTR_MASK) >> PTR_SHIFT,
            }
            .into());
        }
        Ok(false)
    }

    /// Wait for room for `n` commands under [`Timeouts::command_space`].
    async fn wait_room<H: Sleep + Diag + ?Sized>(&mut self, hal: &H, n: u32) -> Result<()> {
        let bound = self.timeouts.command_space;
        wait::until(hal, Wait::CommandSpace, bound, || match self.has_room(n) {
            Ok(true) => Some(Ok(())),
            Ok(false) => None,
            Err(e) => Some(Err(e)),
        })
        .await?
    }

    /// Wait for `t` under [`Timeouts::completion`] (Linux `wait_on_sem()`).
    pub async fn wait<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        t: Ticket,
    ) -> Result<()> {
        let bound: Bound = self.timeouts.completion;
        wait::until(
            hal,
            Wait::CompletionWait { seq: t.seq },
            bound,
            || match self.poll(hal, t) {
                Ok(false) => None,
                Ok(true) => Some(Ok(())),
                Err(e) => Some(Err(e)),
            },
        )
        .await?
    }

    /// Queue `cmds`, however many, then a completion wait, and wait for it
    /// (Linux's `iommu_queue_command()` loop + `iommu_completion_wait()`):
    /// commands go out in batches as the IOMMU makes room, each batch
    /// published with one tail write.
    pub async fn issue<H, I>(&mut self, hal: &H, cmds: I) -> Result<()>
    where
        H: Sleep + Barrier + Diag + ?Sized,
        I: IntoIterator<Item = Cmd>,
    {
        let mut cmds = cmds.into_iter().peekable();
        while cmds.peek().is_some() {
            self.wait_room(hal, 2).await?;
            // Leave one slot for the completion wait.
            let room = self.ring.free() - SLACK - 1;
            let mut queued = 0;
            while queued < room {
                let Some(c) = cmds.next() else { break };
                let _ = self.ring.push(&c.to_bytes());
                queued += 1;
            }
            self.ring_tail(hal);
        }
        self.wait_room(hal, 1).await?;
        let t = self.submit_cmds(hal, core::iter::empty())?;
        self.wait(hal, t).await
    }

    /// Apply `flush` and wait for it.
    pub async fn invalidate<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        flush: &Flush,
    ) -> Result<()> {
        let n = u32::try_from(flush.command_count() + 1).unwrap_or(u32::MAX);
        if n + SLACK < self.ring.size() {
            self.wait_room(hal, n).await?;
            let t = self.submit(hal, flush)?;
            return self.wait(hal, t).await;
        }
        self.issue(hal, flush.commands()).await
    }

    /// Linux `amd_iommu_flush_all_caches()`: `INVALIDATE_IOMMU_ALL` when
    /// the IOMMU has it (`FEATURE_IA`), otherwise every device table entry,
    /// interrupt table and domain up to the table's last id, then a
    /// completion wait.
    pub async fn flush_all<H: Sleep + Barrier + Diag + ?Sized>(
        &mut self,
        hal: &H,
        unit: &Unit,
    ) -> Result<()> {
        if unit.features.invalidate_all() {
            return self.issue(hal, [Cmd::inv_all()]).await;
        }
        let last = unit.last_devid;
        self.issue(hal, (0..=last).map(Cmd::inv_dte)).await?;
        self.issue(hal, (0..=last).map(Cmd::inv_irt)).await?;
        self.issue(
            hal,
            (0..=last).map(|d| Cmd::inv_iommu_pages(d, 0, u64::MAX, true)),
        )
        .await
    }
}

/// An iterator with a known length (a flush's commands are counted once).
struct ExactLen<I>(I, usize);

impl<I: Iterator<Item = Cmd>> Iterator for ExactLen<I> {
    type Item = Cmd;
    fn next(&mut self) -> Option<Cmd> {
        let c = self.0.next()?;
        self.1 = self.1.saturating_sub(1);
        Some(c)
    }
    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.1, Some(self.1))
    }
}

impl<I: Iterator<Item = Cmd>> ExactSizeIterator for ExactLen<I> {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sizes_and_sequences() {
        assert_eq!(log_len_code(4096), Some(8));
        assert_eq!(log_len_code(8192), Some(9));
        assert_eq!(log_len_code(8191), Some(8));
        assert_eq!(log_len_code(4095), None);
        assert_eq!(log_len_code(1 << 30), Some(15));
        assert!(seq_done(5, 5) && seq_done(6, 5) && !seq_done(4, 5));
        assert!(seq_done(0, u64::MAX));
    }
}
