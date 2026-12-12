//! The message unit's host memory and the sync data path: SCSI IO
//! requests posted with a request descriptor (`scsih_qcmd()`,
//! `_base_put_smid_scsi_io()`), the reply descriptor post queues and the
//! reply free queue (`_base_process_reply_queue()`), the internal request
//! slots the control path posts through (`_base_put_smid_default()`,
//! `_base_put_smid_hi_priority()`), and event acknowledgement
//! (`_base_async_event()`).
//!
//! [`MessageUnit`] is synchronous, never waits and never formats.
//!
//! ## Memory ordering
//!
//! [`submit`](MessageUnit::submit) writes the request frame and its chain
//! segments, `sync_for_device`s them, issues [`Fence::DmaWrite`] and
//! stores the 64-bit request descriptor (Linux: the `wmb()` in
//! `_base_writeq()`). [`completions`](MessageUnit::completions) reads a
//! reply descriptor after `sync_for_cpu`; once it is not `UNUSED` it
//! issues [`Fence::DmaRead`] before reading the reply frame, the sense
//! buffer or the request frame. It writes the descriptor back as all ones
//! and returns each reply frame to the reply free queue (synced, fenced,
//! then `ReplyFreeHostIndex`), and when the scan ends it fences and writes
//! the queue's `ReplyPostHostIndex`.

use hw::tags::TagSet;
use hw::{Barrier, BusAddr, DmaBuffer, Fence, Mmio, Segment};
use scsi::Command;

use crate::error::{Invalid, Result};
use crate::queue::{ACK_SLOTS, Geometry, MAX_REPLY_QUEUES, MAX_SLOTS, next, same_4gb};
use crate::regs::{REPLY_FREE_HOST_INDEX, REQUEST_DESCRIPTOR_POST_LOW};
use crate::wire::desc::{DESCRIPTOR_BYTES, ReplyDescriptor, RequestDescriptor, UNUSED};
use crate::wire::event::{
    DISC_RC_COMPLETED, Discovery, EVENT_DATA, EventReply, TopologyChangeList, code,
    event_ack_request,
};
use crate::wire::scsi_io::{self, Outcome, SENSE_BYTES, ScsiIo, ScsiIoReply, state};
use crate::wire::sgl::{self, At, SglError};
use crate::wire::{IocStatus, ReplyHeader, function};

/// The largest request frame a message unit takes (`IOCRequestFrameSize`
/// of every MPI 2.x IOC is 128 bytes).
pub const MAX_REQUEST_BYTES: usize = 256;
/// Bytes of a reply frame a [`Reply`] keeps.
pub const REPLY_COPY_BYTES: usize = 128;
/// Bytes of event data an [`Event`] keeps.
pub const EVENT_DATA_BYTES: usize = REPLY_COPY_BYTES - EVENT_DATA;

/// A SCSI IO request.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// The target's device handle.
    pub dev_handle: u16,
    /// The logical unit.
    pub lun: u64,
    /// CDB, direction and data length.
    pub command: Command,
    /// The data buffer's segments.
    pub data: &'a [Segment],
    /// The reply queue (MSI-X index) the completion goes to.
    pub queue: u8,
}

/// An internal request slot: the SMIDs the control path posts through.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Slot {
    /// Task management (a high-priority descriptor).
    Task,
    /// Config pages, event notification, port enable.
    Control,
    /// Event acknowledgement `i`.
    Ack(u8),
}

/// A SCSI IO completion.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScsiDone {
    /// The SMID [`MessageUnit::submit`] returned.
    pub smid: u16,
    /// What it means.
    pub outcome: Outcome,
    /// Bytes not transferred (`scsi_bufflen - TransferCount`).
    pub residual: u32,
    /// Sense bytes in the request's sense buffer ([`MessageUnit::sense`]).
    pub sense_len: u8,
    /// `IOCStatus` (success for a success descriptor).
    pub ioc_status: IocStatus,
    /// `IOCLogInfo`.
    pub log_info: u32,
}

/// A reply to an internal request, copied out of its reply frame.
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Reply {
    /// The request's SMID.
    pub smid: u16,
    /// Its slot.
    pub slot: Slot,
    /// Bytes copied (`MsgLength * 4`, at most [`REPLY_COPY_BYTES`]).
    pub len: u8,
    /// The reply frame.
    pub bytes: [u8; REPLY_COPY_BYTES],
}

impl Reply {
    /// The reply frame.
    #[must_use]
    pub fn frame(&self) -> &[u8] {
        &self.bytes[..usize::from(self.len)]
    }
    /// Its default reply fields.
    #[must_use]
    pub fn header(&self) -> ReplyHeader {
        ReplyHeader::parse(self.frame())
    }
}

impl core::fmt::Debug for Reply {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Reply")
            .field("smid", &self.smid)
            .field("slot", &self.slot)
            .field("header", &self.header())
            .finish_non_exhaustive()
    }
}

/// An unsolicited event notification (an address reply with SMID 0).
#[derive(Clone, Copy, PartialEq, Eq)]
pub struct Event {
    /// The notification's header.
    pub reply: EventReply,
    /// The IOC asked for an Event Ack and every ack slot was busy: the
    /// caller sends it with [`MessageUnit::ack_event`] (Linux's
    /// `delayed_event_ack_list`).
    pub ack_pending: bool,
    /// Event data bytes kept.
    pub data_len: u8,
    /// The event data.
    pub data: [u8; EVENT_DATA_BYTES],
}

impl Event {
    /// The event data.
    #[must_use]
    pub fn data(&self) -> &[u8] {
        &self.data[..usize::from(self.data_len)]
    }
    /// A SAS topology change list.
    #[must_use]
    pub fn topology(&self) -> Option<TopologyChangeList> {
        (self.reply.event == code::SAS_TOPOLOGY_CHANGE_LIST)
            .then(|| TopologyChangeList::parse(self.data()))
    }
    /// A SAS discovery event.
    #[must_use]
    pub fn discovery(&self) -> Option<Discovery> {
        (self.reply.event == code::SAS_DISCOVERY).then(|| Discovery::parse(self.data()))
    }
    /// Discovery has completed.
    #[must_use]
    pub fn discovery_completed(&self) -> bool {
        self.discovery()
            .is_some_and(|d| d.reason_code == DISC_RC_COMPLETED)
    }
}

impl core::fmt::Debug for Event {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Event")
            .field("event", &self.reply.event)
            .field("context", &self.reply.context)
            .field("ack_required", &self.reply.ack_required)
            .field("ack_pending", &self.ack_pending)
            .field("data", &self.data())
            .finish_non_exhaustive()
    }
}

/// What a reply queue scan yields.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Completion {
    /// A SCSI IO completed.
    Scsi(ScsiDone),
    /// An internal request (task management, config, events, port
    /// enable) was answered: the control path's.
    Reply(Reply),
    /// The IOC sent an event.
    Event(Event),
}

/// Where the message unit's indices are: [`MessageUnit::state`] takes it,
/// [`MessageUnit::from_parts`] puts it back.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MuState {
    /// Next descriptor to read, per reply queue.
    pub post: [u16; MAX_REPLY_QUEUES as usize],
    /// `ReplyFreeHostIndex` as last written.
    pub free_host: u16,
    /// Outstanding SCSI IO tags (tag `t` is SMID `t + 1`).
    pub outstanding: u64,
    /// The task management slot is in use.
    pub task_busy: bool,
    /// The control slot is in use.
    pub control_busy: bool,
    /// Busy ack slots.
    pub acks: u8,
}

impl MuState {
    /// Can a message unit of `geo` be in this state?
    #[must_use]
    pub fn fits(&self, geo: &Geometry) -> bool {
        let usable = if geo.slots >= MAX_SLOTS {
            u64::MAX
        } else {
            (1u64 << geo.slots) - 1
        };
        let queues = usize::from(geo.reply_queues());
        self.outstanding & !usable == 0
            && self.free_host < geo.reply_free_depth
            && self.acks >> ACK_SLOTS == 0
            && self.post[..queues]
                .iter()
                .all(|&p| p < geo.reply_post_depth)
            && self.post[queues..].iter().all(|&p| p == 0)
    }
}

/// The addresses IOC Init carries, from [`MessageUnit::reset`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InitAddresses {
    /// `SystemRequestFrameBaseAddress`.
    pub request_frames: u64,
    /// `ReplyFreeQueueAddress`.
    pub reply_free_queue: u64,
    /// `ReplyDescriptorPostQueueAddress`.
    pub reply_post_queues: u64,
    /// `SenseBufferAddressHigh`.
    pub sense_high: u32,
    /// `SystemReplyAddressHigh`.
    pub reply_high: u32,
}

/// The host memory of one IOC's message unit. See the [module docs](self).
pub struct MessageUnit<M, D> {
    regs: M,
    geo: Geometry,
    requests: D,
    replies: D,
    tags: TagSet<u64>,
    post: [u16; MAX_REPLY_QUEUES as usize],
    free_host: u16,
    task_busy: bool,
    control_busy: bool,
    acks: u8,
}

fn need_len<D: DmaBuffer>(d: &D, need: usize) -> Result<()> {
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

impl<M: Mmio, D: DmaBuffer> MessageUnit<M, D> {
    /// A message unit over caller memory: `requests` of
    /// [`Geometry::requests_bytes`] and `replies` of
    /// [`Geometry::replies_bytes`], both 16-byte aligned and each inside
    /// one 4 GiB window. Writes nothing; [`reset`](Self::reset) prepares
    /// the queues for IOC Init.
    pub fn new(regs: M, requests: D, replies: D, geo: &Geometry) -> Result<Self> {
        if geo.request_bytes > MAX_REQUEST_BYTES || geo.slots == 0 || geo.slots > MAX_SLOTS {
            return Err(Invalid::Geometry(crate::queue::GeometryError::Frames).into());
        }
        need_len(&requests, geo.requests_bytes())?;
        need_len(&replies, geo.replies_bytes())?;
        for d in [&requests, &replies] {
            if !d.bus_addr().is_aligned(crate::queue::REGION_ALIGN) {
                return Err(Invalid::BufferMisaligned {
                    align: crate::queue::REGION_ALIGN,
                }
                .into());
            }
        }
        if same_4gb(requests.bus_addr().0, geo.requests_bytes()).is_none()
            || same_4gb(replies.bus_addr().0, geo.replies_bytes()).is_none()
        {
            return Err(Invalid::Crosses4GiB.into());
        }
        Ok(Self {
            regs,
            geo: *geo,
            requests,
            replies,
            tags: TagSet::with_count(u32::from(geo.slots)),
            post: [0; MAX_REPLY_QUEUES as usize],
            free_host: geo.reply_free_depth - 1,
            task_busy: false,
            control_busy: false,
            acks: 0,
        })
    }

    /// The geometry.
    #[inline]
    #[must_use]
    pub const fn geometry(&self) -> &Geometry {
        &self.geo
    }

    /// Prepare the queues for IOC Init (`_base_make_ioc_operational()`):
    /// every reply frame's address in the reply free queue, every reply
    /// descriptor all ones, every index zero, every internal slot free.
    /// Outstanding SCSI IO tags are kept ([`abandon`](Self::abandon) them
    /// after a reset). Returns what IOC Init carries.
    pub fn reset(&mut self) -> InitAddresses {
        let g = self.geo;
        let rb = self.replies.bus_addr().0;
        let fq = g.free_queue_offset();
        for i in 0..g.reply_free_depth {
            let addr = rb as u32 + g.reply_frame_offset(i) as u32;
            self.replies.write_u32_le(fq + 4 * usize::from(i), addr);
        }
        self.replies
            .sync_for_device(fq, usize::from(g.reply_free_depth) * 4);
        let pq = g.post_queue_offset(0);
        let pq_len = g.replies_bytes() - pq;
        let ones = [0xffu8; 256];
        let mut at = pq;
        while at < pq + pq_len {
            let n = ones.len().min(pq + pq_len - at);
            self.replies.write_bytes(at, &ones[..n]);
            at += n;
        }
        self.replies.sync_for_device(pq, pq_len);
        self.post = [0; MAX_REPLY_QUEUES as usize];
        self.free_host = g.reply_free_depth - 1;
        self.task_busy = false;
        self.control_busy = false;
        self.acks = 0;
        InitAddresses {
            request_frames: self.requests.bus_addr().0,
            reply_free_queue: rb + fq as u64,
            reply_post_queues: rb + pq as u64,
            sense_high: (self.requests.bus_addr().0 >> 32) as u32,
            reply_high: (rb >> 32) as u32,
        }
    }

    /// Hand the queues to the IOC after IOC Init: `ReplyFreeHostIndex =
    /// depth - 1`, every queue's host index zero.
    pub fn publish<B: Barrier + ?Sized>(&self, b: &B) {
        b.fence(Fence::DmaWrite);
        self.regs
            .write32(REPLY_FREE_HOST_INDEX.offset, u32::from(self.free_host));
        for q in 0..self.geo.reply_queues() {
            let (reg, v) = self.geo.post_host_index(q, 0);
            self.regs.write32(reg, v);
        }
    }

    /// The SMID of an internal slot.
    #[inline]
    #[must_use]
    pub const fn smid_of(&self, slot: Slot) -> u16 {
        match slot {
            Slot::Task => self.geo.task_smid(),
            Slot::Control => self.geo.control_smid(),
            Slot::Ack(i) => self.geo.ack_smid(i as u16),
        }
    }

    fn slot_of(&self, smid: u16) -> Option<Slot> {
        let g = &self.geo;
        if smid == g.task_smid() {
            Some(Slot::Task)
        } else if smid == g.control_smid() {
            Some(Slot::Control)
        } else if smid >= g.ack_smid(0) && smid < g.ack_smid(ACK_SLOTS) {
            Some(Slot::Ack((smid - g.ack_smid(0)) as u8))
        } else {
            None
        }
    }

    /// Is an internal slot in use?
    #[must_use]
    pub const fn slot_busy(&self, slot: Slot) -> bool {
        match slot {
            Slot::Task => self.task_busy,
            Slot::Control => self.control_busy,
            Slot::Ack(i) => self.acks & (1 << i) != 0,
        }
    }

    fn set_busy(&mut self, slot: Slot, busy: bool) {
        match slot {
            Slot::Task => self.task_busy = busy,
            Slot::Control => self.control_busy = busy,
            Slot::Ack(i) => {
                if busy {
                    self.acks |= 1 << i;
                } else {
                    self.acks &= !(1 << i);
                }
            }
        }
    }

    #[inline]
    fn post_descriptor<B: Barrier + ?Sized>(&self, b: &B, d: RequestDescriptor) {
        b.fence(Fence::DmaWrite);
        self.regs
            .write64(REQUEST_DESCRIPTOR_POST_LOW.offset, d.encode());
    }

    /// Post an internal request (`msg`, at most a request frame) on its
    /// slot: a high-priority descriptor for [`Slot::Task`], a default one
    /// otherwise, its reply on queue 0. Never waits; the reply comes back
    /// from [`completions`](Self::completions) as [`Completion::Reply`].
    pub fn submit_message<B: Barrier + ?Sized>(
        &mut self,
        b: &B,
        slot: Slot,
        msg: &[u8],
    ) -> Result<u16> {
        if self.slot_busy(slot) {
            return Err(Invalid::Busy.into());
        }
        let rb = self.geo.request_bytes;
        if msg.len() > rb {
            return Err(Invalid::BufferTooSmall {
                need: msg.len(),
                have: rb,
            }
            .into());
        }
        let smid = self.smid_of(slot);
        let mut f = [0u8; MAX_REQUEST_BYTES];
        f[..msg.len()].copy_from_slice(msg);
        let at = self.geo.frame_offset(smid);
        self.requests.write_bytes(at, &f[..rb]);
        self.requests.sync_for_device(at, rb);
        self.set_busy(slot, true);
        let d = match slot {
            Slot::Task => RequestDescriptor::HighPriority { msix: 0, smid },
            Slot::Control | Slot::Ack(_) => RequestDescriptor::Default { msix: 0, smid },
        };
        self.post_descriptor(b, d);
        Ok(smid)
    }

    /// Give up on an internal request (its wait timed out): a late reply
    /// is dropped.
    pub fn cancel(&mut self, slot: Slot) {
        self.set_busy(slot, false);
    }

    /// Acknowledge an event whose [`Event::ack_pending`] is set.
    pub fn ack_event<B: Barrier + ?Sized>(&mut self, b: &B, event: &Event) -> Result<()> {
        let Some(i) = (0..ACK_SLOTS as u8).find(|&i| self.acks & (1 << i) == 0) else {
            return Err(Invalid::Busy.into());
        };
        let msg = event_ack_request(event.reply.event, event.reply.context);
        self.submit_message(b, Slot::Ack(i), &msg).map(|_| ())
    }

    /// Build `req` on a free SMID and post it (`scsih_qcmd()`). Never waits.
    #[inline]
    #[allow(clippy::many_single_char_names)] // g, b, f, at: the geometry, barrier, frame, offset
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: &Request<'_>) -> Result<u16> {
        let g = self.geo;
        if req.queue >= g.reply_queues() {
            return Err(Invalid::Queue(req.queue).into());
        }
        if req.command.cdb.len > 16 {
            return Err(Invalid::CdbLength(req.command.cdb.len).into());
        }
        let max = g.sgl.max_segments();
        if req.data.len() > max {
            return Err(Invalid::TooManySegments {
                have: req.data.len(),
                max,
            }
            .into());
        }
        let Some(tag) = self.tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let smid = u16::from(tag) + 1;
        let base = self.requests.bus_addr().0;
        let mut f = [0u8; MAX_REQUEST_BYTES];
        let rb = g.request_bytes;
        ScsiIo {
            function: function::SCSI_IO_REQUEST,
            dev_handle: req.dev_handle,
            lun: req.lun,
            cdb: req.command.cdb,
            direction: req.command.direction,
            data_len: req.command.data_len,
            sense_low: (base + g.sense_offset(smid) as u64) as u32,
            tlr: false,
        }
        .encode(&mut f);
        let chains = g.chain_offset(smid);
        let cb = g.sgl.chain_bytes;
        let requests = &mut self.requests;
        let built = sgl::build_into(
            &g.sgl,
            req.command.direction,
            req.data,
            base + chains as u64,
            &mut |at, e: &[u8]| match at {
                At::Frame(o) => f[o..o + e.len()].copy_from_slice(e),
                At::Chain(k, o) => requests.write_bytes(chains + k * cb + o, e),
            },
        );
        let built = match built {
            Ok(b) => b,
            Err(e) => {
                self.tags.release(tag);
                return Err(match e {
                    SglError::TooLong => Invalid::SegmentTooLong.into(),
                    _ => Invalid::TooManySegments {
                        have: req.data.len(),
                        max,
                    }
                    .into(),
                });
            }
        };
        f[crate::wire::hdr::CHAIN_OFFSET] = built.chain_offset;
        let at = g.frame_offset(smid);
        self.requests.write_bytes(at, &f[..rb]);
        self.requests.sync_for_device(at, rb);
        if built.chains_used > 0 {
            self.requests
                .sync_for_device(chains, built.chains_used * cb);
        }
        self.post_descriptor(
            b,
            RequestDescriptor::ScsiIo {
                msix: req.queue,
                smid,
                dev_handle: req.dev_handle,
            },
        );
        Ok(smid)
    }

    /// Scan reply queue `queue` (`_base_process_reply_queue()`): yields
    /// every completion and event; dropping the iterator tells the IOC
    /// how far the host has read. A queue the unit does not have yields
    /// nothing.
    #[inline]
    pub fn completions<'a, B: Barrier + ?Sized>(
        &'a mut self,
        b: &'a B,
        queue: u8,
    ) -> Completions<'a, M, D, B> {
        Completions {
            valid: queue < self.geo.reply_queues(),
            mu: self,
            b,
            queue,
            moved: false,
        }
    }

    /// Has the IOC posted anything on `queue`?
    #[inline]
    pub fn has_completions<B: Barrier + ?Sized>(&self, b: &B, queue: u8) -> bool {
        if queue >= self.geo.reply_queues() {
            return false;
        }
        let at = self.geo.post_queue_offset(queue)
            + usize::from(self.post[usize::from(queue)]) * DESCRIPTOR_BYTES;
        self.replies.sync_for_cpu(at, DESCRIPTOR_BYTES);
        let used = ReplyDescriptor::decode(self.replies.read_u64_le(at)) != ReplyDescriptor::Unused;
        if used {
            b.fence(Fence::DmaRead);
        }
        used
    }

    /// The reply frame at `frame` (a 32-bit address the IOC posted), if it
    /// is one of ours (`reply_dma_min_address`..`max`, on a frame boundary).
    fn reply_offset(&self, frame: u32) -> Option<usize> {
        let base = self.replies.bus_addr().0 as u32;
        let off = frame.wrapping_sub(base) as usize;
        let g = &self.geo;
        (off < usize::from(g.reply_free_depth) * g.reply_bytes && off.is_multiple_of(g.reply_bytes))
            .then_some(off)
    }

    /// Give a reply frame back to the IOC (`reply free queue handling`).
    fn free_reply<B: Barrier + ?Sized>(&mut self, b: &B, frame: u32) {
        let g = self.geo;
        self.free_host = next(self.free_host, g.reply_free_depth);
        let at = g.free_queue_offset() + 4 * usize::from(self.free_host);
        self.replies.write_u32_le(at, frame);
        self.replies.sync_for_device(at, 4);
        b.fence(Fence::DmaWrite);
        self.regs
            .write32(REPLY_FREE_HOST_INDEX.offset, u32::from(self.free_host));
    }

    /// Copy the sense data of `smid` into `out` (at most 96 bytes);
    /// returns the bytes copied. Valid from its completion until the SMID
    /// is submitted again.
    pub fn sense(&self, smid: u16, out: &mut [u8]) -> usize {
        if smid == 0 || smid > self.geo.slots {
            return 0;
        }
        let n = out.len().min(SENSE_BYTES);
        let at = self.geo.sense_offset(smid);
        self.requests.sync_for_cpu(at, n);
        self.requests.read_bytes(at, &mut out[..n]);
        n
    }

    /// Outstanding SCSI IO tags (bit `t` is SMID `t + 1`).
    #[inline]
    #[must_use]
    pub fn outstanding(&self) -> u64 {
        self.tags.reserved()
    }

    /// Is `smid` an outstanding SCSI IO?
    #[inline]
    #[must_use]
    pub fn is_outstanding(&self, smid: u16) -> bool {
        smid >= 1 && smid <= self.geo.slots && self.tags.is_reserved((smid - 1) as u8)
    }

    /// Outstanding SCSI IO tags to `dev_handle` (and `lun`, if given),
    /// read back from their request frames (host-written; the IOC only
    /// reads them).
    #[must_use]
    pub fn outstanding_for(&self, dev_handle: u16, lun: Option<u64>) -> u64 {
        let mut m = self.tags.reserved();
        let mut hit = 0u64;
        while m != 0 {
            let t = m.trailing_zeros();
            m &= m - 1;
            let at = self.geo.frame_offset(t as u16 + 1);
            self.requests.sync_for_cpu(at, scsi_io::off::CDB);
            let h = self.requests.read_u16_le(at + scsi_io::off::DEV_HANDLE);
            let mut l = [0u8; 8];
            self.requests.read_bytes(at + scsi_io::off::LUN, &mut l);
            if h == dev_handle && lun.is_none_or(|x| scsi::Lun(l).to_u64() == x) {
                hit |= 1 << t;
            }
        }
        hit
    }

    /// Release every outstanding SCSI IO tag (after a hard reset, or when
    /// the caller gives up on them); returns them.
    pub fn abandon(&mut self) -> u64 {
        self.tags.take_all()
    }

    /// Where the unit is: what [`from_parts`](Self::from_parts) needs,
    /// with [`into_buffers`](Self::into_buffers), to rebuild it in another
    /// context. Reads no memory and no register.
    #[must_use]
    pub fn state(&self) -> MuState {
        MuState {
            post: self.post,
            free_host: self.free_host,
            outstanding: self.tags.reserved(),
            task_busy: self.task_busy,
            control_busy: self.control_busy,
            acks: self.acks,
        }
    }

    /// Reassemble a unit from its memory, a register handle, its geometry
    /// and a [`state`](Self::state) taken elsewhere. Touches neither the
    /// memory nor a register. Fails as [`new`](Self::new) does, or with
    /// [`Invalid::MuState`] when the state does not fit the geometry.
    pub fn from_parts(
        regs: M,
        requests: D,
        replies: D,
        geo: &Geometry,
        st: MuState,
    ) -> Result<Self> {
        let mut mu = Self::new(regs, requests, replies, geo)?;
        if !st.fits(geo) {
            return Err(Invalid::MuState.into());
        }
        let mut tags: TagSet<u64> = TagSet::with_count(u32::from(geo.slots));
        let mut m = st.outstanding;
        while m != 0 {
            let t = m.trailing_zeros() as u8;
            m &= m - 1;
            tags.reserve_tag(t);
        }
        mu.tags = tags;
        mu.post = st.post;
        mu.free_host = st.free_host;
        mu.task_busy = st.task_busy;
        mu.control_busy = st.control_busy;
        mu.acks = st.acks;
        Ok(mu)
    }

    /// The requests and replies buffers, for a bench or test standing in
    /// for the IOC.
    pub fn buffers_mut(&mut self) -> (&mut D, &mut D) {
        (&mut self.requests, &mut self.replies)
    }

    /// Give back the requests and replies buffers (in that order).
    pub fn into_buffers(self) -> (D, D) {
        (self.requests, self.replies)
    }

    /// Finish SCSI IO `smid` from a reply frame copy (`None` for a success
    /// descriptor).
    fn finish_scsi(&mut self, smid: u16, reply: Option<&[u8]>) -> Option<ScsiDone> {
        if !self.is_outstanding(smid) {
            return None;
        }
        self.tags.release((smid - 1) as u8);
        let Some(r) = reply else {
            return Some(ScsiDone {
                smid,
                outcome: Outcome::GOOD,
                residual: 0,
                sense_len: 0,
                ioc_status: IocStatus::SUCCESS,
                log_info: 0,
            });
        };
        let r = ScsiIoReply::parse(r);
        let at = self.geo.frame_offset(smid);
        self.requests
            .sync_for_cpu(at + scsi_io::off::DATA_LENGTH, 4);
        self.requests.sync_for_cpu(at + scsi_io::off::CDB, 1);
        let data_len = self.requests.read_u32_le(at + scsi_io::off::DATA_LENGTH);
        let opcode = self.requests.read_u8(at + scsi_io::off::CDB);
        let outcome = Outcome::decide(&r, 0, opcode);
        let residual = if r.ioc_status.code() == IocStatus::SCSI_DATA_OVERRUN {
            0
        } else {
            data_len.saturating_sub(r.transfer_count)
        };
        let sense_len = if r.scsi_state & state::AUTOSENSE_VALID != 0 {
            r.sense_count.min(SENSE_BYTES as u32) as u8
        } else {
            0
        };
        Some(ScsiDone {
            smid,
            outcome,
            residual,
            sense_len,
            ioc_status: r.ioc_status,
            log_info: r.log_info,
        })
    }
}

/// The reply queue scan [`MessageUnit::completions`] returns.
pub struct Completions<'a, M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> {
    mu: &'a mut MessageUnit<M, D>,
    b: &'a B,
    queue: u8,
    valid: bool,
    moved: bool,
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Iterator for Completions<'_, M, D, B> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        if !self.valid {
            return None;
        }
        let mu = &mut *self.mu;
        let q = usize::from(self.queue);
        loop {
            let g = mu.geo;
            let at = g.post_queue_offset(self.queue) + usize::from(mu.post[q]) * DESCRIPTOR_BYTES;
            mu.replies.sync_for_cpu(at, DESCRIPTOR_BYTES);
            let d = ReplyDescriptor::decode(mu.replies.read_u64_le(at));
            if d == ReplyDescriptor::Unused {
                return None;
            }
            self.b.fence(Fence::DmaRead);
            // linux: rpf->Words = cpu_to_le64(ULLONG_MAX)
            mu.replies.write_u64_le(at, UNUSED);
            mu.replies.sync_for_device(at, DESCRIPTOR_BYTES);
            mu.post[q] = next(mu.post[q], g.reply_post_depth);
            self.moved = true;
            match d {
                ReplyDescriptor::Success { smid, .. } => {
                    if let Some(done) = mu.finish_scsi(smid, None) {
                        return Some(Completion::Scsi(done));
                    }
                }
                ReplyDescriptor::Address { smid, frame, .. } => {
                    let mut bytes = [0u8; REPLY_COPY_BYTES];
                    let mut len = 0usize;
                    if let Some(off) = mu.reply_offset(frame) {
                        mu.replies.sync_for_cpu(off, g.reply_bytes);
                        let n = g.reply_bytes.min(REPLY_COPY_BYTES);
                        mu.replies.read_bytes(off, &mut bytes[..n]);
                        len = (usize::from(bytes[crate::wire::hdr::MSG_LENGTH]) * 4).min(n);
                        mu.free_reply(self.b, frame);
                    }
                    let reply = &bytes[..len];
                    if smid == 0 {
                        if len == 0
                            || bytes[crate::wire::hdr::FUNCTION] != function::EVENT_NOTIFICATION
                        {
                            continue;
                        }
                        let header = EventReply::parse(reply);
                        let data_len = len.saturating_sub(EVENT_DATA).min(EVENT_DATA_BYTES);
                        let mut data = [0u8; EVENT_DATA_BYTES];
                        data[..data_len].copy_from_slice(&reply[EVENT_DATA..EVENT_DATA + data_len]);
                        let mut ev = Event {
                            reply: header,
                            ack_pending: false,
                            data_len: data_len as u8,
                            data,
                        };
                        if header.ack_required {
                            // linux: _base_async_event() acks at once when it gets a SMID.
                            ev.ack_pending = mu.ack_event(self.b, &ev).is_err();
                        }
                        return Some(Completion::Event(ev));
                    }
                    if smid <= g.slots {
                        let r = (len > 0).then_some(reply);
                        if let Some(done) = mu.finish_scsi(smid, r) {
                            return Some(Completion::Scsi(done));
                        }
                        continue;
                    }
                    let Some(slot) = mu.slot_of(smid) else {
                        continue;
                    };
                    if !mu.slot_busy(slot) {
                        continue;
                    }
                    mu.set_busy(slot, false);
                    if matches!(slot, Slot::Ack(_)) {
                        continue;
                    }
                    return Some(Completion::Reply(Reply {
                        smid,
                        slot,
                        len: len as u8,
                        bytes,
                    }));
                }
                ReplyDescriptor::Unused | ReplyDescriptor::Other { .. } => {}
            }
        }
    }
}

impl<M: Mmio, D: DmaBuffer, B: Barrier + ?Sized> Drop for Completions<'_, M, D, B> {
    fn drop(&mut self) {
        if self.moved {
            self.b.fence(Fence::DmaWrite);
            let index = self.mu.post[usize::from(self.queue)];
            let (reg, v) = self.mu.geo.post_host_index(self.queue, index);
            self.mu.regs.write32(reg, v);
        }
    }
}

/// The bus address of SMID `smid`'s request frame.
#[inline]
#[must_use]
pub fn frame_addr(requests: BusAddr, geo: &Geometry, smid: u16) -> BusAddr {
    requests.offset(geo.frame_offset(smid) as u64)
}
