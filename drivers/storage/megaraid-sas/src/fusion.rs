//! The Fusion data path: SCSI commands as MPT request frames posted by
//! request descriptor, completions from one reply descriptor queue per
//! MSI-X vector (`megasas_build_and_issue_cmd_fusion()`,
//! `megasas_build_io_fusion()`, `complete_cmd_fusion()`).
//!
//! ## Who owns what
//!
//! The firmware finds SMID `n`'s request frame at `request_base + n * 256`
//! (`SystemRequestFrameBaseAddress`, IOC INIT). The controller's
//! [`Fusion`](crate::transport::Fusion) transport owns the pool's head
//! (SMID 0, never posted, and SMID 1 for its own DCMDs); each
//! [`FusionQueue`] owns a run of SMIDs whose frames the caller places in
//! the pool after it ([`FusionGeometry::frames_at`]), a chain frame and a
//! sense buffer per SMID, and one reply descriptor queue (one MSI-X
//! vector). A request descriptor names the reply queue the completion
//! goes to (`MSIxIndex`), so a queue submits and reaps only its own
//! commands and queues run in independent contexts: there is nothing
//! shared between them but the register BAR.
//!
//! ## Memory ordering
//!
//! [`submit`](FusionQueue::submit) writes the frame (and chain), syncs
//! them for the device, issues [`Fence::DmaWrite`] and writes the
//! descriptor. [`completions`](FusionQueue::completions) syncs and reads
//! a reply descriptor; once it is not `UNUSED` (the ownership check) it
//! issues [`Fence::DmaRead`] before reading the frame's status. The host
//! writes each consumed descriptor back to all ones (synced for the
//! device), and before the reply post host index write that hands the
//! slots back issues [`Fence::DmaWrite`] (Linux's `wmb()`).

use hw::tags::TagSet;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio};
use mpi2::desc::{DESCRIPTOR_BYTES, ReplyDescriptor, RequestWord, UNUSED};

use crate::error::{Invalid, Result};
use crate::io::{Completion, MAX_SLOTS, Request, Target, need_len, restore_tags};
use crate::quirks::FusionInfo;
use crate::regs::{
    FwStatus, INBOUND_LOW_QUEUE_PORT, INBOUND_SINGLE_QUEUE_PORT, REPLY_POST_HOST_INDEX,
    SUP_REPLY_POST_HOST_INDEX, ScratchPad1,
};
use crate::transport::{FIRST_QUEUE_SMID, Queues};
use crate::wire::Outcome;
use crate::wire::frame::MfiStatus;
use crate::wire::mpt::{
    self, CHAIN_FRAME_BYTES, FUSION_INTERNAL_CMDS, FUSION_IOCTL_CMDS, IO_FRAME_SIZE, IoRequest,
    IoStatus, MAX_NUM_SGE, SENSE_BUFFER_SIZE,
};

/// The most reply queues this driver sets up (Linux: up to 128, one per
/// CPU plus one; here one RDPQ chunk, so every queue shares its upper
/// address bits as Invader and later require).
pub const MAX_REPLY_QUEUES: usize = 16;

/// Bytes of a sense buffer slot (`SCSI_SENSE_BUFFERSIZE`, rounded to the
/// 64-byte alignment Linux's sense pool keeps).
pub const SENSE_SLOT: usize = 128;
/// Bytes of chain frame and sense buffer per command.
pub const SGL_SLOT: usize = CHAIN_FRAME_BYTES + SENSE_SLOT;

/// `megasas_write_64bit_req_desc()` (one 64-bit store to
/// `inbound_low_queue_port`), or with `atomic` the low half to
/// `inbound_single_queue_port` (`megasas_fire_cmd_fusion()`). The caller
/// has fenced.
#[inline]
pub(crate) fn post_descriptor<M: Mmio>(regs: &M, atomic: bool, d: RequestWord) {
    if atomic {
        regs.write(INBOUND_SINGLE_QUEUE_PORT, d.low());
    } else {
        regs.write64(INBOUND_LOW_QUEUE_PORT.offset, d.encode());
    }
}

/// What the firmware said while READY, as the queues need it
/// (`megasas_init_fw()`, `megasas_fusion_update_can_queue()`,
/// `megasas_configure_queue_sizes()`, `megasas_init_adapter_fusion()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionGeometry {
    /// The generation.
    pub info: FusionInfo,
    /// `max_fw_cmds` (one less than the firmware's count).
    pub max_fw_cmds: u16,
    /// `ldio_threshold` (dual queue depth firmware), or 0.
    pub ldio_threshold: u16,
    /// The most SCSI commands all queues together may have outstanding:
    /// `max_scsi_cmds` (`max_fw_cmds` less the internal and ioctl
    /// commands), and no more than `ldio_threshold` where that is set.
    pub max_scsi_cmds: u16,
    /// `fusion->reply_q_depth`.
    pub reply_depth: u32,
    /// Reply queues available (the firmware's count, at most
    /// [`MAX_REPLY_QUEUES`]; 1 without MSI-X).
    pub reply_queues: u8,
    /// The firmware does MSI-X (status word bit 26).
    pub msix: bool,
    /// `msix_combined`: reply post host indices at
    /// `SUP_REPLY_POST_HOST_INDEX[msix / 8]`.
    pub combined: bool,
    /// `is_rdpq`: reply queues are named one by one (RDPQ array).
    pub rdpq: bool,
    /// SMID 0's frame (`SystemRequestFrameBaseAddress`).
    pub request_base: BusAddr,
    /// `max_chain_frame_sz` the firmware takes (this driver uses
    /// [`CHAIN_FRAME_BYTES`]).
    pub max_chain_frame: u32,
}

impl FusionGeometry {
    /// From the READY status word and scratch pads 1 and 2.
    #[must_use]
    pub const fn compute(
        info: FusionInfo,
        status: FwStatus,
        sp1: ScratchPad1,
        sp2: u32,
        request_base: BusAddr,
    ) -> Self {
        let (max_fw_cmds, ldio_threshold) =
            mpt::fusion_can_queue(status.get(FwStatus::MAX_CMDS) as u16, sp2, &info);
        let internal = FUSION_INTERNAL_CMDS + FUSION_IOCTL_CMDS;
        let mut max_scsi = max_fw_cmds.saturating_sub(internal);
        if ldio_threshold != 0 && ldio_threshold < max_scsi {
            max_scsi = ldio_threshold;
        }
        // linux: msix_enable = status & 0x4000000.
        let msix = status.is_set(FwStatus::IEEE);
        let fw_queues = info.reply_queues(sp1);
        let queues = if !msix {
            1
        } else if fw_queues > MAX_REPLY_QUEUES as u16 {
            MAX_REPLY_QUEUES as u8
        } else {
            fw_queues as u8
        };
        Self {
            info,
            max_fw_cmds,
            ldio_threshold,
            max_scsi_cmds: max_scsi,
            reply_depth: mpt::reply_q_depth(max_fw_cmds),
            reply_queues: queues,
            msix,
            combined: msix && info.combined(fw_queues),
            rdpq: msix && info.ext_reply_queues && sp1.is_set(ScratchPad1::RDPQ_MODE),
            request_base,
            max_chain_frame: sp1.max_chain_frame(),
        }
    }

    /// Bytes of one reply queue.
    #[inline]
    #[must_use]
    pub const fn reply_queue_bytes(&self) -> usize {
        self.reply_depth as usize * DESCRIPTOR_BYTES
    }
    /// Bytes of request frames for `slots` commands.
    #[inline]
    #[must_use]
    pub const fn frames_bytes(slots: u32) -> usize {
        slots as usize * IO_FRAME_SIZE
    }
    /// Bytes of chain frames and sense buffers for `slots` commands.
    #[inline]
    #[must_use]
    pub const fn sgl_bytes(slots: u32) -> usize {
        slots as usize * SGL_SLOT
    }
    /// Where a queue whose first SMID is `smid` must place its frames.
    #[inline]
    #[must_use]
    pub const fn frames_at(&self, smid: u16) -> BusAddr {
        BusAddr(self.request_base.0 + smid as u64 * IO_FRAME_SIZE as u64)
    }
    /// Where reply queue `msix` sits in a contiguous (non-RDPQ) pool
    /// starting at `pool`.
    #[inline]
    #[must_use]
    pub const fn reply_at(&self, pool: BusAddr, msix: u8) -> BusAddr {
        BusAddr(pool.0 + msix as u64 * self.reply_queue_bytes() as u64)
    }
    /// The most segments one command takes.
    #[inline]
    #[must_use]
    pub const fn max_segments(&self) -> usize {
        MAX_NUM_SGE
    }
}

/// The first SMID of a queue whose frames start at `frames`, if that is
/// an SMID position of the pool at `base` holding `slots` SMIDs within
/// `FIRST_QUEUE_SMID..=max_smid`.
#[inline]
#[must_use]
pub const fn first_smid(base: u64, frames: u64, slots: u32, max_smid: u16) -> Option<u16> {
    if frames < base {
        return None;
    }
    let off = frames - base;
    if !off.is_multiple_of(IO_FRAME_SIZE as u64) {
        return None;
    }
    let smid = off / IO_FRAME_SIZE as u64;
    if smid < FIRST_QUEUE_SMID as u64 || slots == 0 || smid + slots as u64 - 1 > max_smid as u64 {
        return None;
    }
    Some(smid as u16)
}

/// What IOC INIT needs from the queues ([`FusionQueues::reset`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionInit {
    /// Reply queues given.
    pub count: u8,
    /// MSI-X indices seen (bit per index).
    pub present: u32,
    /// An index was given twice, or is past [`MAX_REPLY_QUEUES`].
    pub duplicate: bool,
    /// Each queue's reply descriptor ring, by MSI-X index.
    pub reply: [u64; MAX_REPLY_QUEUES],
    /// The queues' depth (all must match the geometry's).
    pub depth: u32,
    /// `SenseBufferAddressHigh`.
    pub sense_high: u32,
    /// The queues' sense buffers do not share their upper 32 bits.
    pub sense_mixed: bool,
    /// MSI-X vectors are in use (`HostMSIxVectors` is the count; 0 for
    /// one INTx line).
    pub msix: bool,
}

/// Where a [`FusionQueue`] is, for moving it between contexts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionQueueState {
    /// `last_reply_idx`.
    pub index: u32,
    /// Outstanding tags.
    pub outstanding: u64,
    /// Atomic descriptors in use.
    pub atomic: bool,
}

impl FusionQueueState {
    /// Can a queue of `slots` over a reply queue of `depth` be in this
    /// state?
    #[inline]
    #[must_use]
    pub const fn fits(&self, depth: u32, slots: u32) -> bool {
        crate::io::QueueState {
            consumer: self.index,
            outstanding: self.outstanding,
            desynced: false,
        }
        .fits(depth, slots)
    }
}

/// A [`FusionQueue`]'s shape: which reply queue, how many commands,
/// and the OS timeout its non-read/write commands carry.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueShape {
    /// The reply queue (MSI-X index).
    pub msix: u8,
    /// Command slots, at most [`MAX_SLOTS`] and
    /// [`FusionGeometry::max_scsi_cmds`].
    pub slots: u32,
    /// `scsi_cmd_to_rq(scmd)->timeout / HZ` (seconds) for the RAID
    /// context's `timeout_value`.
    pub timeout_s: u16,
}

/// One reply queue (MSI-X vector) and the SMIDs that complete on it. See
/// the [module docs](self).
pub struct FusionQueue<M, D> {
    regs: M,
    info: FusionInfo,
    msix: u8,
    combined: bool,
    atomic: bool,
    first_smid: u16,
    slots: u32,
    frames: D,
    sgl: D,
    reply: D,
    depth: u32,
    index: u32,
    tags: TagSet<u64>,
    timeout_s: u16,
    max_segments: usize,
}

const ALL_ONES: [u8; 256] = [0xff; 256];

impl<M: Mmio, D: DmaBuffer> FusionQueue<M, D> {
    /// A queue of `shape.slots` commands on reply queue `shape.msix`, over caller
    /// memory: `frames` of [`FusionGeometry::frames_bytes`] at an SMID
    /// position of the request pool ([`FusionGeometry::frames_at`]),
    /// `sgl` of [`FusionGeometry::sgl_bytes`] (64-byte aligned) and `reply`
    /// of [`FusionGeometry::reply_queue_bytes`] (16-byte aligned; in a
    /// contiguous pool at [`FusionGeometry::reply_at`] without RDPQ).
    /// Writes nothing; [`reset`](Self::reset) prepares the reply
    /// queue for IOC INIT.
    pub fn new(
        regs: M,
        frames: D,
        sgl: D,
        reply: D,
        geo: &FusionGeometry,
        shape: QueueShape,
    ) -> Result<Self> {
        let QueueShape {
            msix,
            slots,
            timeout_s,
        } = shape;
        let max = (geo.max_scsi_cmds as u32).min(MAX_SLOTS);
        if slots == 0 || slots > max {
            return Err(Invalid::Slots { slots, max }.into());
        }
        if msix >= geo.reply_queues {
            return Err(Invalid::ReplyQueues.into());
        }
        need_len(&frames, FusionGeometry::frames_bytes(slots))?;
        need_len(&sgl, FusionGeometry::sgl_bytes(slots))?;
        need_len(&reply, geo.reply_queue_bytes())?;
        if !sgl.bus_addr().is_aligned(64) {
            return Err(Invalid::BufferMisaligned { align: 64 }.into());
        }
        if !reply.bus_addr().is_aligned(16) {
            return Err(Invalid::BufferMisaligned { align: 16 }.into());
        }
        let Some(first) = first_smid(
            geo.request_base.0,
            frames.bus_addr().0,
            slots,
            geo.max_fw_cmds,
        ) else {
            return Err(Invalid::Placement.into());
        };
        let sgl_end = sgl.bus_addr().0 + FusionGeometry::sgl_bytes(slots) as u64 - 1;
        if sgl_end >> 32 != sgl.bus_addr().0 >> 32 {
            return Err(Invalid::ReplyQueues.into());
        }
        if !geo.info.control_64bit {
            crate::io::below_4g(&frames)?;
            crate::io::below_4g(&sgl)?;
            crate::io::below_4g(&reply)?;
        }
        Ok(Self {
            regs,
            info: geo.info,
            msix,
            combined: geo.combined,
            atomic: false,
            first_smid: first,
            slots,
            frames,
            sgl,
            reply,
            depth: geo.reply_depth,
            index: 0,
            tags: TagSet::with_count(slots),
            timeout_s,
            max_segments: geo.max_segments(),
        })
    }

    /// Write every reply descriptor to `UNUSED` (all ones) and the index
    /// to zero (`megasas_alloc_reply_fusion()`, `megasas_reset_reply_desc()`),
    /// keeping outstanding tags. Descriptors go back to 64-bit writes
    /// until [`set_atomic`](Self::set_atomic).
    pub fn reset(&mut self) {
        let bytes = self.depth as usize * DESCRIPTOR_BYTES;
        let mut at = 0;
        while at < bytes {
            let n = (bytes - at).min(ALL_ONES.len());
            self.reply.write_bytes(at, &ALL_ONES[..n]);
            at += n;
        }
        self.reply.sync_for_device(0, bytes);
        self.index = 0;
        self.atomic = false;
    }

    /// Post with atomic (32-bit) descriptors: after IOC INIT, what
    /// [`Fusion::atomic_descriptors`](crate::transport::Fusion::atomic_descriptors)
    /// reports.
    pub fn set_atomic(&mut self, on: bool) {
        self.atomic = on;
    }

    /// This queue's MSI-X index.
    #[must_use]
    pub const fn msix(&self) -> u8 {
        self.msix
    }
    /// The SMID of tag 0.
    #[must_use]
    pub const fn first_smid(&self) -> u16 {
        self.first_smid
    }
    /// The slots.
    #[must_use]
    pub const fn slots(&self) -> u32 {
        self.slots
    }
    /// The most segments [`submit`](Self::submit) takes.
    #[must_use]
    pub const fn max_segments(&self) -> usize {
        self.max_segments
    }
    /// Outstanding tags.
    #[must_use]
    pub fn outstanding(&self) -> u64 {
        self.tags.reserved()
    }
    /// The reply ring's bus address.
    #[must_use]
    pub fn reply_addr(&self) -> BusAddr {
        self.reply.bus_addr()
    }

    #[inline]
    const fn chain_offset(tag: u8) -> usize {
        tag as usize * SGL_SLOT
    }
    #[inline]
    const fn sense_offset(tag: u8) -> usize {
        tag as usize * SGL_SLOT + CHAIN_FRAME_BYTES
    }
    fn sense_high(&self) -> u32 {
        (self.sgl.bus_addr().0 >> 32) as u32
    }

    /// Build `req`'s request frame on a free tag and post its descriptor
    /// (`megasas_build_and_issue_cmd_fusion()`). Never waits.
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
        let (logical, device) = match req.target {
            Target::Logical(t) => (true, t),
            Target::Physical(t) => (false, t),
        };
        let sgl = self.sgl.bus_addr().0;
        let io = IoRequest {
            logical,
            device: u16::from(device),
            lun: req.lun,
            cdb: req.command.cdb,
            dir: req.command.direction,
            data_len: req.command.data_len,
            sense: sgl + Self::sense_offset(tag) as u64,
            chain: sgl + Self::chain_offset(tag) as u64,
            timeout_s: self.timeout_s,
        };
        let mut frame = [0u8; IO_FRAME_SIZE];
        let mut chain = [0u8; CHAIN_FRAME_BYTES];
        let Some(e) = mpt::encode_io(&self.info, &io, req.data, &mut frame, &mut chain) else {
            self.tags.release(tag);
            return Err(Invalid::TooManySegments {
                have: req.data.len(),
                max: self.max_segments,
            }
            .into());
        };
        let fo = usize::from(tag) * IO_FRAME_SIZE;
        self.frames.write_bytes(fo, &frame);
        self.frames.sync_for_device(fo, IO_FRAME_SIZE);
        if e.chain_bytes > 0 {
            let co = Self::chain_offset(tag);
            self.sgl.write_bytes(co, &chain[..e.chain_bytes]);
            self.sgl.sync_for_device(co, e.chain_bytes);
        }
        b.fence(Fence::DmaWrite);
        let smid = self.first_smid + u16::from(tag);
        let d = mpt::request(e.kind, self.msix, smid, e.dev_handle);
        post_descriptor(&self.regs, self.atomic, d);
        Ok(tag)
    }

    /// Has the firmware written the next reply descriptor?
    #[inline]
    pub fn has_completions<B: Barrier + ?Sized>(&self, _b: &B) -> bool {
        let at = self.index as usize * DESCRIPTOR_BYTES;
        self.reply.sync_for_cpu(at, DESCRIPTOR_BYTES);
        ReplyDescriptor::decode(self.reply.read_u64_le(at)) != ReplyDescriptor::Unused
    }

    /// Reap the reply queue (`complete_cmd_fusion()`): yields each
    /// completed command and releases its tag; dropping the iterator
    /// writes the reply post host index. Descriptors for SMIDs this queue
    /// does not own (the control path's DCMDs on queue 0, stale ones) are
    /// consumed and skipped.
    #[inline]
    pub fn completions<'a, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
    ) -> FusionCompletions<'a, M, D, B> {
        FusionCompletions {
            q: self,
            b,
            moved: false,
        }
    }

    /// Copy `tag`'s sense data into `out` (at most 96 bytes); the bytes
    /// copied. Valid from its [`Completion`] until the tag is reused.
    pub fn sense(&self, tag: u8, out: &mut [u8]) -> usize {
        if u32::from(tag) >= self.slots {
            return 0;
        }
        let n = out.len().min(usize::from(SENSE_BUFFER_SIZE));
        let at = Self::sense_offset(tag);
        self.sgl.sync_for_cpu(at, n);
        self.sgl.read_bytes(at, &mut out[..n]);
        n
    }

    /// The bytes `tag`'s command moved (`io_request->DataLength` as the
    /// firmware left it: Linux's residual is the request length less
    /// this). Valid from its [`Completion`] until the tag is reused.
    #[must_use]
    pub fn transferred(&self, tag: u8) -> u32 {
        if u32::from(tag) >= self.slots {
            return 0;
        }
        let at = usize::from(tag) * IO_FRAME_SIZE + mpi2::scsi_io::off::DATA_LENGTH;
        self.frames.sync_for_cpu(at, 4);
        self.frames.read_u32_le(at)
    }

    /// Release every outstanding tag; returns them.
    pub fn abandon(&mut self) -> u64 {
        self.tags.take_all()
    }

    /// Where the queue is (indices only).
    #[must_use]
    pub fn state(&self) -> FusionQueueState {
        FusionQueueState {
            index: self.index,
            outstanding: self.tags.reserved(),
            atomic: self.atomic,
        }
    }

    /// Reassemble a queue from its memory, register handle, geometry,
    /// shape and a [`state`](Self::state) taken elsewhere. Touches
    /// neither memory nor registers.
    pub fn from_parts(
        regs: M,
        frames: D,
        sgl: D,
        reply: D,
        geo: &FusionGeometry,
        shape: QueueShape,
        state: FusionQueueState,
    ) -> Result<Self> {
        let mut q = Self::new(regs, frames, sgl, reply, geo, shape)?;
        let slots = shape.slots;
        if !state.fits(q.depth, slots) {
            return Err(Invalid::QueueState.into());
        }
        q.index = state.index;
        q.atomic = state.atomic;
        q.tags = restore_tags(slots, state.outstanding);
        Ok(q)
    }

    /// Give back the frames, the chain/sense buffer and the reply queue.
    pub fn into_buffers(self) -> (D, D, D) {
        (self.frames, self.sgl, self.reply)
    }

    /// The reply queue, for a bench or test standing in for the firmware.
    pub fn reply_mut(&mut self) -> &mut D {
        &mut self.reply
    }

    /// Write the reply post host index (`complete_cmd_fusion()`), fenced.
    #[inline]
    fn publish_index<B: Barrier + ?Sized>(&self, b: &B) {
        b.fence(Fence::DmaWrite);
        let (reg, v) = mpt::host_index_write(self.msix, self.index, self.combined);
        match reg {
            Some(n) => self.regs.write(SUP_REPLY_POST_HOST_INDEX.at(n, 0x10), v),
            None => self.regs.write(REPLY_POST_HOST_INDEX, v),
        }
    }
}

/// The scan [`FusionQueue::completions`] returns.
pub struct FusionCompletions<'a, M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> {
    q: &'a mut FusionQueue<M, D>,
    b: &'a B,
    moved: bool,
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Iterator for FusionCompletions<'_, M, D, B> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let q = &mut *self.q;
        loop {
            let at = q.index as usize * DESCRIPTOR_BYTES;
            q.reply.sync_for_cpu(at, DESCRIPTOR_BYTES);
            let (_, smid) = ReplyDescriptor::decode(q.reply.read_u64_le(at)).posted()?;
            self.b.fence(Fence::DmaRead);
            // linux: desc->Words = ULLONG_MAX; last_reply_idx++ (wrapping).
            q.reply.write_u64_le(at, UNUSED);
            q.reply.sync_for_device(at, DESCRIPTOR_BYTES);
            q.index = mpt::next_reply_index(q.index, q.depth);
            self.moved = true;
            let Some(off) = smid.checked_sub(q.first_smid) else {
                continue;
            };
            let Ok(tag) = u8::try_from(off) else { continue };
            if u32::from(tag) >= q.slots || !q.tags.is_reserved(tag) {
                continue;
            }
            let fo = usize::from(tag) * IO_FRAME_SIZE;
            q.frames.sync_for_cpu(fo, IO_FRAME_SIZE);
            let mut f = [0u8; IO_FRAME_SIZE];
            q.frames.read_bytes(fo, &mut f);
            let st = IoStatus::parse(&f[..]);
            q.tags.release(tag);
            let outcome = Outcome::decide_fusion(MfiStatus(st.status), st.ex_status);
            let sense = matches!(outcome, Outcome::Done { sense: true, .. });
            return Some(Completion {
                tag,
                queue: q.msix,
                outcome,
                sense_len: if sense { SENSE_BUFFER_SIZE } else { 0 },
            });
        }
    }
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Drop for FusionCompletions<'_, M, D, B> {
    fn drop(&mut self) {
        if self.moved {
            self.q.publish_index(self.b);
        }
    }
}

/// Several [`FusionQueue`]s as the reset ladder and IOC INIT see them.
pub struct FusionQueues<'a, M, D> {
    /// The queues, any order.
    pub queues: &'a mut [FusionQueue<M, D>],
    /// MSI-X vectors are in use (one per queue); `false` for one INTx
    /// line (`HostMSIxVectors = 0`).
    pub msix: bool,
}

impl<'a, M: Mmio, D: DmaBuffer> FusionQueues<'a, M, D> {
    /// Over `queues`.
    pub fn new(queues: &'a mut [FusionQueue<M, D>], msix: bool) -> Self {
        Self { queues, msix }
    }
    /// Every queue back to its post-reset state; what IOC INIT needs
    /// ([`Queues::reset`]).
    pub fn reset(&mut self) -> FusionInit {
        Queues::reset(self)
    }

    /// [`FusionQueue::set_atomic`] on every queue.
    pub fn set_atomic(&mut self, on: bool) {
        for q in self.queues.iter_mut() {
            q.set_atomic(on);
        }
    }
}

impl<M: Mmio, D: DmaBuffer> Queues for FusionQueues<'_, M, D> {
    type Init = FusionInit;

    fn in_flight(&self) -> u32 {
        self.queues
            .iter()
            .map(|q| q.outstanding().count_ones())
            .sum()
    }

    fn reap<B: Barrier + ?Sized>(&mut self, b: &B, done: &mut impl FnMut(Completion)) {
        for q in self.queues.iter_mut() {
            for c in q.completions(b) {
                done(c);
            }
        }
    }

    fn reset(&mut self) -> FusionInit {
        let mut init = FusionInit {
            count: 0,
            present: 0,
            duplicate: false,
            reply: [0; MAX_REPLY_QUEUES],
            depth: 0,
            sense_high: 0,
            sense_mixed: false,
            msix: self.msix,
        };
        for (i, q) in self.queues.iter_mut().enumerate() {
            q.reset();
            let m = usize::from(q.msix);
            if m >= MAX_REPLY_QUEUES || init.present & (1 << m) != 0 {
                init.duplicate = true;
                continue;
            }
            init.present |= 1 << m;
            init.reply[m] = q.reply.bus_addr().0;
            if i == 0 {
                init.depth = q.depth;
                init.sense_high = q.sense_high();
            } else {
                init.sense_mixed |= q.sense_high() != init.sense_high;
                if q.depth != init.depth {
                    init.depth = 0;
                }
            }
            init.count = init.count.saturating_add(1);
        }
        init
    }

    fn reissue<B: Barrier + ?Sized>(&mut self, _: &B) -> u64 {
        0
    }

    fn requeue(&mut self, done: &mut impl FnMut(Completion)) -> u32 {
        let mut n = 0;
        for q in self.queues.iter_mut() {
            let mut m = q.abandon();
            while m != 0 {
                let tag = m.trailing_zeros() as u8;
                m &= m - 1;
                n += 1;
                done(Completion {
                    tag,
                    queue: q.msix,
                    outcome: Outcome::Requeue,
                    sense_len: 0,
                });
            }
        }
        n
    }

    fn abandon(&mut self) {
        for q in self.queues.iter_mut() {
            q.abandon();
        }
    }
}

/// `megasas_queue_command()`: SYNCHRONIZE CACHE to a logical drive is
/// completed by the driver (GOOD, not sent) when the firmware does not
/// handle it (`fw_sync_cache_support`, always off on MFI).
#[must_use]
pub fn completed_by_driver(req: &Request<'_>, fw_sync_cache: bool) -> Option<Outcome> {
    // linux: `scmd->cmnd[0] == SYNCHRONIZE_CACHE` (the 10-byte form only).
    let sync = req.command.cdb.bytes[0] == 0x35;
    (sync && matches!(req.target, Target::Logical(_)) && !fw_sync_cache).then_some(Outcome::Done {
        status: scsi::Status::Good,
        sense: false,
    })
}
