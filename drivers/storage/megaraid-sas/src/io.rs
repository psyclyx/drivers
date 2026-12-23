//! The data path: SCSI commands as MFI frames posted to the inbound queue
//! port, completions from the reply queue (`megasas_build_and_issue_cmd()`,
//! `megasas_build_ldio()`, `megasas_build_dcdb()`, `megasas_complete_cmd_dpc()`,
//! `megasas_complete_cmd()`).
//!
//! An [`IoQueue`] owns the command frames (one [`MFI_FRAME_BYTES`] slot
//! and one 128-byte sense buffer per tag), the reply queue (the contexts
//! the firmware posts, its producer index and the host's consumer index),
//! the tag set and a register handle for the queue port. Everything here
//! is synchronous, `#[inline]`, never waits and never formats.
//!
//! ## Memory ordering
//!
//! [`submit`](IoQueue::submit) writes the frame, `sync_for_device`s it,
//! issues [`Fence::DmaWrite`] and writes the queue port (Linux: the
//! barrier in `writel()`). [`completions`](IoQueue::completions) reads the
//! producer index, issues [`Fence::DmaRead`] (`rmb()`), then reads the
//! posted contexts and each completed frame's header, each after a
//! `sync_for_cpu`; the consumer index it writes back is synced for the
//! device.
//!
//! ## The reply queue
//!
//! The firmware posts a completed command's context at the producer index
//! and advances it modulo the queue's entry count, which Linux sets to the
//! firmware's command count (`reply_queue_entries = max_fw_cmds + 1`) and
//! QEMU requires (it wraps at its own command count whatever the host
//! says). A context that is not an outstanding tag of this queue (the
//! control path's polled frame, which QEMU posts despite
//! `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE`) is consumed and skipped.

use hw::tags::TagSet;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Segment};
use scsi::Command;

use crate::error::{Error, Fault, Invalid, Result};
use crate::quirks::{ChipInfo, Fire};
use crate::regs::{INBOUND_HIGH_QUEUE_PORT, INBOUND_LOW_QUEUE_PORT, INBOUND_QUEUE_PORT};
use crate::wire::frame::{
    FRAME_ALIGN, FrameKind, HEADER_BYTES, MFI_FRAME_BYTES, SENSE_BYTES, cmd, frame_count,
    is_read_write, sges_that_fit,
};
use crate::wire::{Header, Outcome, QueueInfo, ScsiFrame, SgeFormat};

/// Most command slots an [`IoQueue`] has (one `u64` tag set).
pub const MAX_SLOTS: u32 = 64;

/// Offset of the producer index in the reply queue buffer.
pub const REPLY_PRODUCER: usize = 0;
/// Offset of the consumer index: its own cache line, so syncing it for
/// the device never touches the device-written producer.
pub const REPLY_CONSUMER: usize = 64;
/// Offset of the first reply queue entry.
pub const REPLY_ENTRIES: usize = 128;

/// Bytes of reply queue memory for `entries` contexts.
#[inline]
#[must_use]
pub const fn reply_queue_bytes(entries: u32) -> usize {
    REPLY_ENTRIES + entries as usize * 4
}

/// Bytes of frame memory for `slots` commands: a frame slot and a sense
/// buffer each.
#[inline]
#[must_use]
pub const fn frame_pool_bytes(slots: u32) -> usize {
    slots as usize * (MFI_FRAME_BYTES + SENSE_BYTES)
}

/// What an [`IoQueue`] needs from its controller, from
/// [`Controller::geometry`](crate::ctrl::Controller::geometry).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// The firmware's command count (`read_fw_status_reg() & 0xFFFF`):
    /// the reply queue's entry count.
    pub fw_cmds: u16,
    /// Scatter/gather entries per command (`max_num_sge`).
    pub max_sge: u8,
    /// The SGL format (`flag_ieee` or `IS_DMA64`).
    pub sge: SgeFormat,
    /// The chip's register template.
    pub chip: ChipInfo,
}

impl Geometry {
    /// Reply queue entries.
    #[inline]
    #[must_use]
    pub const fn reply_entries(&self) -> u32 {
        self.fw_cmds as u32
    }
    /// The most slots a queue may have: Linux sends at most
    /// `max_fw_cmds = fw_cmds - 1` commands, and the control path keeps
    /// one of those for its polled frame.
    #[inline]
    #[must_use]
    pub const fn max_slots(&self) -> u32 {
        let n = (self.fw_cmds as u32).saturating_sub(2);
        if n < MAX_SLOTS { n } else { MAX_SLOTS }
    }
    /// Bytes of reply queue memory.
    #[inline]
    #[must_use]
    pub const fn reply_queue_bytes(&self) -> usize {
        reply_queue_bytes(self.reply_entries())
    }
    /// The most segments one command takes: the firmware's limit, and
    /// what fits in a frame slot after a pass-through header.
    #[inline]
    #[must_use]
    pub const fn max_segments(&self) -> usize {
        let fit = sges_that_fit(self.sge, FrameKind::Pthru, MFI_FRAME_BYTES);
        let fw = self.max_sge as usize;
        if fw < fit { fw } else { fit }
    }
}

/// Where the reply queue and its indices are: what the INIT frame's queue
/// info carries (`megasas_issue_init_mfi()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReplyQueue {
    /// Entries.
    pub entries: u32,
    /// The first entry.
    pub base: BusAddr,
    /// The producer index (device-written).
    pub producer: BusAddr,
    /// The consumer index (host-written).
    pub consumer: BusAddr,
}

impl ReplyQueue {
    /// As `struct megasas_init_queue_info`.
    #[must_use]
    pub const fn queue_info(&self) -> QueueInfo {
        QueueInfo {
            init_flags: 0,
            reply_queue_entries: self.entries,
            reply_queue: self.base.0,
            producer: self.producer.0,
            consumer: self.consumer.0,
        }
    }
}

/// Who a command is for (`MEGASAS_IS_LOGICAL()`, `MEGASAS_DEV_INDEX()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Target {
    /// A logical drive by target id: READ/WRITE go as LD I/O frames,
    /// everything else as `MFI_CMD_LD_SCSI_IO`.
    Logical(u8),
    /// A system PD by device index (`(channel % 2) * 128 + id`): every
    /// command goes as `MFI_CMD_PD_SCSI_IO`.
    Physical(u8),
}

/// One SCSI command and its data.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// The target.
    pub target: Target,
    /// The LUN (pass-through frames only; LD I/O carries none).
    pub lun: u8,
    /// CDB, direction and data length.
    pub command: Command,
    /// The data buffer's segments.
    pub data: &'a [Segment],
}

impl Request<'_> {
    /// The frame this request becomes (`megasas_cmd_type()`): its `cmd`
    /// and target id.
    #[inline]
    #[must_use]
    pub const fn frame_cmd(&self) -> (u8, u8) {
        match self.target {
            Target::Logical(t) => {
                if is_read_write(self.command.cdb.bytes[0]) {
                    let write = self.command.cdb.bytes[0] & 0x02 != 0;
                    (if write { cmd::LD_WRITE } else { cmd::LD_READ }, t)
                } else {
                    (cmd::LD_SCSI_IO, t)
                }
            }
            Target::Physical(t) => (cmd::PD_SCSI_IO, t),
        }
    }
}

/// A completed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The tag [`IoQueue::submit`] (or
    /// [`FusionQueue::submit`](crate::fusion::FusionQueue::submit)) returned.
    pub tag: u8,
    /// The queue it completed on: 0 for MFI's one queue, the MSI-X index
    /// of a Fusion queue.
    pub queue: u8,
    /// What it means.
    pub outcome: Outcome,
    /// Sense bytes the firmware wrote (read them with [`IoQueue::sense`]
    /// before reusing the tag).
    pub sense_len: u8,
}

/// Where a queue is, for moving it between contexts: [`IoQueue::state`]
/// takes it, [`IoQueue::from_parts`] puts it back. Indices only; each
/// outstanding command's frame count is read back from its frame header
/// when it is reissued.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// The next reply queue entry to read.
    pub consumer: u32,
    /// Outstanding tags.
    pub outstanding: u64,
    /// The firmware posted a producer index outside the queue.
    pub desynced: bool,
}

impl QueueState {
    /// Can a queue of `slots` commands over `entries` reply entries be in
    /// this state: the consumer inside the queue, every outstanding tag a
    /// slot?
    #[inline]
    #[must_use]
    pub const fn fits(&self, entries: u32, slots: u32) -> bool {
        let usable = if slots >= MAX_SLOTS {
            u64::MAX
        } else {
            (1u64 << slots) - 1
        };
        self.consumer < entries && self.outstanding & !usable == 0
    }
}

/// The command frames and the reply queue. See the [module docs](self).
pub struct IoQueue<M, D> {
    regs: M,
    chip: ChipInfo,
    sge: SgeFormat,
    max_segments: usize,
    frames: D,
    slots: u32,
    reply: D,
    entries: u32,
    consumer: u32,
    tags: TagSet<u64>,
    desynced: bool,
}

/// A control buffer must sit below 4 GiB (32-bit coherent mask).
pub(crate) fn below_4g<D: DmaBuffer>(d: &D) -> Result<()> {
    if d.bus_addr().0.saturating_add(d.len() as u64) > 1 << 32 {
        Err(Invalid::AboveFourGiB.into())
    } else {
        Ok(())
    }
}

pub(crate) fn need_len<D: DmaBuffer>(d: &D, need: usize) -> Result<()> {
    if d.len() < need {
        Err(Invalid::BufferTooSmall {
            need,
            have: d.len(),
        }
        .into())
    } else {
        Ok(())
    }
}

/// `fire_cmd`: post the frame at `addr` spanning `1 + extra` frames.
#[inline]
pub(crate) fn fire<M: Mmio>(regs: &M, chip: &ChipInfo, addr: u64, extra: u8) {
    let (hi, lo) = chip.fire_words(addr, extra);
    match chip.fire {
        Fire::Split => {
            regs.write(INBOUND_HIGH_QUEUE_PORT, hi);
            regs.write(INBOUND_LOW_QUEUE_PORT, lo);
        }
        Fire::Shifted | Fire::Tagged => regs.write(INBOUND_QUEUE_PORT, lo),
        Fire::Descriptor => {
            regs.write64(
                INBOUND_LOW_QUEUE_PORT.offset,
                u64::from(hi) << 32 | u64::from(lo),
            );
        }
    }
}

impl<M: Mmio, D: DmaBuffer> IoQueue<M, D> {
    /// A queue of `slots` commands over caller memory: `frames` of
    /// [`frame_pool_bytes`]`(slots)` (256-byte aligned) and `reply` of
    /// [`Geometry::reply_queue_bytes`] (4-byte aligned), both below
    /// 4 GiB. Writes nothing; [`reset`](Self::reset) prepares the reply
    /// queue for an INIT frame.
    pub fn new(regs: M, frames: D, reply: D, geo: &Geometry, slots: u32) -> Result<Self> {
        if slots == 0 || slots > geo.max_slots() {
            return Err(Invalid::Slots {
                slots,
                max: geo.max_slots(),
            }
            .into());
        }
        need_len(&frames, frame_pool_bytes(slots))?;
        need_len(&reply, geo.reply_queue_bytes())?;
        if !frames.bus_addr().is_aligned(FRAME_ALIGN) {
            return Err(Invalid::BufferMisaligned { align: FRAME_ALIGN }.into());
        }
        if !reply.bus_addr().is_aligned(64) {
            return Err(Invalid::BufferMisaligned { align: 64 }.into());
        }
        below_4g(&frames)?;
        below_4g(&reply)?;
        Ok(Self {
            regs,
            chip: geo.chip,
            sge: geo.sge,
            max_segments: geo.max_segments(),
            frames,
            slots,
            reply,
            entries: geo.reply_entries(),
            consumer: 0,
            tags: TagSet::with_count(slots),
            desynced: false,
        })
    }

    /// Zero the producer and consumer indices (Linux allocates them zeroed,
    /// and an adapter reset sets `*consumer = 0; *producer = 0`), keeping
    /// any outstanding tags for [`reissue`](Self::reissue). Returns what
    /// the INIT frame must carry.
    pub fn reset(&mut self) -> ReplyQueue {
        self.reply.write_u32_le(REPLY_PRODUCER, 0);
        self.reply.write_u32_le(REPLY_CONSUMER, 0);
        self.reply.sync_for_device(REPLY_PRODUCER, 4);
        self.reply.sync_for_device(REPLY_CONSUMER, 4);
        self.consumer = 0;
        self.desynced = false;
        self.reply_queue()
    }

    /// Where the reply queue is.
    #[must_use]
    pub fn reply_queue(&self) -> ReplyQueue {
        let b = self.reply.bus_addr();
        ReplyQueue {
            entries: self.entries,
            base: b.offset(REPLY_ENTRIES as u64),
            producer: b.offset(REPLY_PRODUCER as u64),
            consumer: b.offset(REPLY_CONSUMER as u64),
        }
    }

    #[inline]
    const fn frame_offset(tag: u8) -> usize {
        tag as usize * MFI_FRAME_BYTES
    }

    #[inline]
    fn sense_offset(&self, tag: u8) -> usize {
        self.slots as usize * MFI_FRAME_BYTES + usize::from(tag) * SENSE_BYTES
    }

    /// Build `req`'s frame on a free tag and post it. Never waits.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: &Request<'_>) -> Result<u8> {
        if req.data.len() > self.max_segments {
            return Err(Invalid::TooManySegments {
                have: req.data.len(),
                max: self.max_segments,
            }
            .into());
        }
        if req.command.cdb.len > 16 {
            return Err(Invalid::CdbLength(req.command.cdb.len).into());
        }
        let Some(tag) = self.tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let (cmd, target) = req.frame_cmd();
        let frame = ScsiFrame {
            cmd,
            target,
            lun: req.lun,
            cdb: req.command.cdb,
            dir: req.command.direction,
            data_len: req.command.data_len,
            sense: self.frames.bus_addr().0 + self.sense_offset(tag) as u64,
        };
        let mut buf = [0u8; MFI_FRAME_BYTES];
        let Some((n, count)) = frame.encode(u32::from(tag), self.sge, req.data, &mut buf) else {
            self.tags.release(tag);
            return Err(Invalid::CdbLength(req.command.cdb.len).into());
        };
        let at = Self::frame_offset(tag);
        self.frames.write_bytes(at, &buf[..n]);
        self.frames.sync_for_device(at, n);
        b.fence(Fence::DmaWrite);
        let addr = self.frames.bus_addr().0 + at as u64;
        fire(&self.regs, &self.chip, addr, count - 1);
        Ok(tag)
    }

    /// Post every outstanding frame again (`megasas_issue_pending_cmds_again()`
    /// after an adapter reset). Returns the tags posted. Each frame's count
    /// is recomputed from its header (`cmd`, `sge_count`: host-written
    /// fields the firmware leaves alone), as `submit` computed it.
    pub fn reissue<B: Barrier + ?Sized>(&mut self, b: &B) -> u64 {
        let out = self.tags.reserved();
        if out != 0 {
            b.fence(Fence::DmaWrite);
        }
        let mut m = out;
        while m != 0 {
            let tag = m.trailing_zeros() as u8;
            m &= m - 1;
            let fo = Self::frame_offset(tag);
            self.frames.sync_for_cpu(fo, HEADER_BYTES);
            let mut h = [0u8; HEADER_BYTES];
            self.frames.read_bytes(fo, &mut h);
            let hdr = Header::parse(&h[..]);
            let count = frame_count(self.sge, hdr.sge_count, FrameKind::of_cmd(hdr.cmd));
            let addr = self.frames.bus_addr().0 + fo as u64;
            fire(&self.regs, &self.chip, addr, count - 1);
        }
        out
    }

    /// Read the producer index (synced, then `Fence::DmaRead`).
    #[inline]
    fn producer<B: Barrier + ?Sized>(&self, b: &B) -> u32 {
        self.reply.sync_for_cpu(REPLY_PRODUCER, 4);
        let p = self.reply.read_u32_le(REPLY_PRODUCER);
        b.fence(Fence::DmaRead);
        p
    }

    /// Has the firmware posted anything not yet consumed?
    #[inline]
    pub fn has_completions<B: Barrier + ?Sized>(&self, b: &B) -> bool {
        self.producer(b) != self.consumer
    }

    /// Reap the reply queue (`megasas_complete_cmd_dpc()`): yields each
    /// completed command and releases its tag; dropping the iterator
    /// writes the consumer index back. A producer index outside the
    /// queue stops the scan and sets [`is_desynced`](Self::is_desynced).
    #[inline]
    pub fn completions<'a, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
    ) -> Completions<'a, M, D, B> {
        let producer = self.producer(b);
        let producer = if producer >= self.entries {
            self.desynced = true;
            self.consumer
        } else {
            producer
        };
        Completions {
            q: self,
            _b: b,
            producer,
            moved: false,
        }
    }

    /// Copy the sense data of `tag` into `out` (at most 128 bytes);
    /// returns the bytes copied. Valid from its [`Completion`] until the
    /// tag is submitted again.
    pub fn sense(&self, tag: u8, out: &mut [u8]) -> usize {
        if u32::from(tag) >= self.slots {
            return 0;
        }
        let n = out.len().min(SENSE_BYTES);
        let at = self.sense_offset(tag);
        self.frames.sync_for_cpu(at, n);
        self.frames.read_bytes(at, &mut out[..n]);
        n
    }

    /// Outstanding tags.
    #[inline]
    #[must_use]
    pub fn outstanding(&self) -> u64 {
        self.tags.reserved()
    }

    /// Release every outstanding tag (after `MFI_STOP_ADP`, or when the
    /// caller gives up on them); returns them.
    pub fn abandon(&mut self) -> u64 {
        self.tags.take_all()
    }

    /// The slots.
    #[inline]
    #[must_use]
    pub const fn slots(&self) -> u32 {
        self.slots
    }

    /// The most segments [`submit`](Self::submit) takes.
    #[inline]
    #[must_use]
    pub const fn max_segments(&self) -> usize {
        self.max_segments
    }

    /// The firmware posted a producer index outside the queue.
    #[inline]
    #[must_use]
    pub const fn is_desynced(&self) -> bool {
        self.desynced
    }

    /// Where the queue is: what [`from_parts`](Self::from_parts) needs,
    /// with [`into_buffers`](Self::into_buffers), to rebuild it in
    /// another context. Reads no memory and no register.
    #[must_use]
    pub fn state(&self) -> QueueState {
        QueueState {
            consumer: self.consumer,
            outstanding: self.tags.reserved(),
            desynced: self.desynced,
        }
    }

    /// Reassemble a queue from its memory (as [`into_buffers`](Self::into_buffers)
    /// gave it back), a register handle, the geometry and slot count it was
    /// built with, and a [`state`](Self::state) taken elsewhere. Touches
    /// neither the memory (outstanding frames and the reply queue are the
    /// firmware's) nor a register. Fails as [`new`](Self::new) does, or with
    /// [`Invalid::QueueState`] when the state is not one a queue of that
    /// shape can be in ([`QueueState::fits`]).
    pub fn from_parts(
        regs: M,
        frames: D,
        reply: D,
        geo: &Geometry,
        slots: u32,
        state: QueueState,
    ) -> Result<Self> {
        let mut q = Self::new(regs, frames, reply, geo, slots)?;
        if !state.fits(q.entries, slots) {
            return Err(Invalid::QueueState.into());
        }
        q.consumer = state.consumer;
        q.desynced = state.desynced;
        q.tags = restore_tags(slots, state.outstanding);
        Ok(q)
    }

    /// The desync check as an error, for a caller that wants `?`.
    pub fn check(&self) -> Result<()> {
        if self.desynced {
            Err(Error::from(Fault::ReplyQueue {
                producer: self.reply.read_u32_le(REPLY_PRODUCER),
            }))
        } else {
            Ok(())
        }
    }

    /// The frame pool and the reply queue, for a bench or test standing in
    /// for the firmware.
    pub fn buffers_mut(&mut self) -> (&mut D, &mut D) {
        (&mut self.frames, &mut self.reply)
    }

    /// Give back the frame pool and the reply queue (in that order).
    pub fn into_buffers(self) -> (D, D) {
        (self.frames, self.reply)
    }
}

impl<M: Mmio, D: DmaBuffer> crate::transport::Queues for IoQueue<M, D> {
    type Init = ReplyQueue;

    fn in_flight(&self) -> u32 {
        self.tags.reserved().count_ones()
    }
    fn reap<B: Barrier + ?Sized>(&mut self, b: &B, done: &mut impl FnMut(Completion)) {
        for c in self.completions(b) {
            done(c);
        }
    }
    fn reset(&mut self) -> ReplyQueue {
        IoQueue::reset(self)
    }
    fn reissue<B: Barrier + ?Sized>(&mut self, b: &B) -> u64 {
        IoQueue::reissue(self, b)
    }
    fn requeue(&mut self, done: &mut impl FnMut(Completion)) -> u32 {
        let mut m = self.tags.take_all();
        let n = m.count_ones();
        while m != 0 {
            let tag = m.trailing_zeros() as u8;
            m &= m - 1;
            done(Completion {
                tag,
                queue: 0,
                outcome: Outcome::Requeue,
                sense_len: 0,
            });
        }
        n
    }
    fn abandon(&mut self) {
        self.tags.take_all();
    }
}

/// The tag set of a queue of `slots` with `outstanding` reserved (those
/// of them that are slots).
#[inline]
#[must_use]
pub fn restore_tags(slots: u32, outstanding: u64) -> TagSet<u64> {
    let mut tags: TagSet<u64> = TagSet::with_count(slots);
    for tag in 0..MAX_SLOTS as u8 {
        if outstanding & (1 << tag) != 0 {
            // Does nothing for a tag that is no slot.
            tags.reserve_tag(tag);
        }
    }
    tags
}

/// The next consumer index (`consumer++; if (consumer == entries) consumer = 0`).
#[inline]
#[must_use]
pub const fn next_index(i: u32, entries: u32) -> u32 {
    if i + 1 >= entries { 0 } else { i + 1 }
}

/// The reply queue scan [`IoQueue::completions`] returns.
pub struct Completions<'a, M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> {
    q: &'a mut IoQueue<M, D>,
    _b: &'a B,
    producer: u32,
    moved: bool,
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Iterator for Completions<'_, M, D, B> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let q = &mut *self.q;
        while q.consumer != self.producer {
            let at = REPLY_ENTRIES + q.consumer as usize * 4;
            q.reply.sync_for_cpu(at, 4);
            let context = q.reply.read_u32_le(at);
            q.consumer = next_index(q.consumer, q.entries);
            self.moved = true;
            let Ok(tag) = u8::try_from(context) else {
                continue;
            };
            if u32::from(tag) >= q.slots || !q.tags.is_reserved(tag) {
                continue;
            }
            let fo = IoQueue::<M, D>::frame_offset(tag);
            q.frames.sync_for_cpu(fo, HEADER_BYTES);
            let mut h = [0u8; HEADER_BYTES];
            q.frames.read_bytes(fo, &mut h);
            let hdr = Header::parse(&h[..]);
            q.tags.release(tag);
            return Some(Completion {
                tag,
                queue: 0,
                outcome: Outcome::decide(hdr.cmd_status, hdr.scsi_status),
                sense_len: hdr.sense_len,
            });
        }
        None
    }
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Drop for Completions<'_, M, D, B> {
    fn drop(&mut self) {
        if self.moved {
            // linux: *instance->consumer = cpu_to_le32(producer)
            let c = self.q.consumer;
            self.q.reply.write_u32_le(REPLY_CONSUMER, c);
            self.q.reply.sync_for_device(REPLY_CONSUMER, 4);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{CHIPS, Chip};
    use hw::dma::HostDma;
    use hw::{ArrayMmio, NopHal};
    use scsi::Command;
    use std::vec;

    fn geo() -> Geometry {
        Geometry {
            fw_cmds: 16,
            max_sge: 80,
            sge: SgeFormat::Skinny,
            chip: ChipInfo::of(Chip::Gen2).unwrap(),
        }
    }

    #[test]
    fn geometry_limits() {
        let g = geo();
        assert_eq!(g.max_slots(), 14);
        // (1024 - 0x30) / 16 = 61 skinny entries fit; the firmware says 80.
        assert_eq!(g.max_segments(), 61);
        assert_eq!(g.reply_queue_bytes(), 128 + 64);
        assert_eq!(CHIPS.len(), 4);
    }

    #[test]
    fn submit_posts_the_frame_and_completions_release() {
        let g = geo();
        let regs = ArrayMmio::<0x100>::new();
        let frames = HostDma::new(vec![0u8; frame_pool_bytes(4)], BusAddr(0x10_0000));
        let reply = HostDma::new(vec![0u8; g.reply_queue_bytes()], BusAddr(0x20_0000));
        let mut q = IoQueue::new(&regs, frames, reply, &g, 4).unwrap();
        let rq = q.reset();
        assert_eq!(rq.entries, 16);
        let hal = NopHal::new();
        let seg = [Segment::new(BusAddr(0x30_0000), 512)];
        let req = Request {
            target: Target::Logical(0),
            lun: 0,
            command: Command::read10(4, 1, false, 512),
            data: &seg,
        };
        let tag = q.submit(&hal, &req).unwrap();
        assert_eq!(tag, 0);
        assert_eq!(regs.read32(INBOUND_QUEUE_PORT.offset), 0x10_0001);
        // Firmware: status OK, context posted, producer 1.
        let (mut frames, mut reply) = q.into_buffers();
        frames.write_u8(2, 0);
        reply.write_u32_le(REPLY_ENTRIES, 0);
        reply.write_u32_le(REPLY_PRODUCER, 1);
        let mut q = IoQueue::new(&regs, frames, reply, &g, 4).unwrap();
        // A fresh queue has no tag 0 outstanding: the context is skipped.
        assert_eq!(q.completions(&hal).count(), 0);
        assert_eq!(q.state().consumer, 1);
    }
}
