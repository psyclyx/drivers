//! The data path: one queue group (`struct pqi_queue_group`: a RAID path
//! inbound queue, an AIO path inbound queue and their outbound queue)
//! carrying SCSI commands (`pqi_raid_submit_io()`, `pqi_aio_submit_io()`,
//! `pqi_start_io()`, `pqi_process_io_intr()`), and the error buffer the
//! firmware writes failed commands' details into.
//!
//! An [`IoQueue`] owns its group's memory ([`GroupLayout`]): both inbound
//! element arrays, the outbound one, the three indices, a chain buffer
//! and a 16-byte record per request slot. Request ids are its slots
//! offset by `first_id`, so several queues (one per CPU or per MSI-X
//! vector) share the controller's id space and its [`ErrorBuffer`]
//! without sharing anything mutable. Everything here is synchronous,
//! `#[inline]`, never waits and never formats.
//!
//! ## Memory ordering
//!
//! [`submit`](IoQueue::submit) writes the chain buffer, the record and
//! the IU's elements, `sync_for_device`s each, issues [`hw::Fence::DmaWrite`]
//! and stores the producer index. [`completions`](IoQueue::completions)
//! syncs and reads the firmware's producer index, checks it, issues
//! [`hw::Fence::DmaRead`], then reads each response (and, for an error,
//! its error element) after a `sync_for_cpu`; dropping the scan stores
//! the consumer index once.

use hw::tags::TagSet;
use hw::{Barrier, ByteSource, DmaBuffer, Mmio, Reg, Segment};
use scsi::Command;

use crate::error::{Fault, Invalid, Result};
use crate::queue::{GroupLayout, Inbound, Outbound, PostError, TAG_RECORD_BYTES};
use crate::regs::ShutdownReason;
use crate::wire::bmic::{Device, LunAddr};
use crate::wire::error_info::{
    AIO_DATA_OFFSET, ERROR_DATA_BYTES, RAID_DATA_OFFSET, aio_outcome, raid_outcome,
};
use crate::wire::iu::{AioRequest, Direction, PathIu, RaidRequest, Response, SgList};
use crate::wire::{
    AioErrorInfo, ERROR_ELEMENT_BYTES, IQ_ELEMENT_BYTES, OQ_ELEMENT_BYTES, Outcome,
    PQI_RESPONSE_IU_AIO_PATH_DISABLED, PQI_RESPONSE_IU_AIO_PATH_IO_ERROR,
    PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS, PQI_RESPONSE_IU_RAID_PATH_IO_ERROR,
    PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS, RaidErrorInfo,
};

/// Most request slots one [`IoQueue`] has (one `u64` tag set).
pub const MAX_SLOTS: u32 = 64;
/// Request ids `0..CONTROL_IDS` belong to the control path
/// ([`crate::ctrl::Controller`]'s synchronous requests and LUN resets;
/// Linux keeps `PQI_RESERVED_IO_SLOTS` for the same).
pub const CONTROL_IDS: u16 = 4;

/// A window of a [`DmaBuffer`] as a [`ByteSource`].
pub(crate) struct Region<'a, D: ?Sized> {
    pub(crate) d: &'a D,
    pub(crate) at: usize,
    pub(crate) len: usize,
}

impl<D: DmaBuffer + ?Sized> ByteSource for Region<'_, D> {
    fn len(&self) -> usize {
        self.len
    }
    fn read_into(&self, offset: usize, dst: &mut [u8]) {
        self.d.read_bytes(self.at + offset, dst);
    }
}

pub(crate) fn need_len<D: DmaBuffer + ?Sized>(d: &D, need: usize) -> Result<()> {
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

pub(crate) fn need_align<D: DmaBuffer + ?Sized>(d: &D, align: u64) -> Result<()> {
    if d.bus_addr().is_aligned(align) {
        Ok(())
    } else {
        Err(Invalid::BufferMisaligned { align }.into())
    }
}

/// Which error element, and of which layout, a completion's sense is in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ErrorRef {
    /// `error_index`.
    pub index: u16,
    /// An AIO element (sense at `0xc`) rather than a RAID one (`0x14`).
    pub aio: bool,
}

/// The error buffer (`ctrl_info->error_buffer`): one 276-byte element per
/// request id, written by the firmware for a command that did not
/// succeed. Shared read-only by every context that completes commands
/// (the controller's control path and each [`IoQueue`]); the caller
/// decides how (a `&` borrow, a static, an `Arc`).
pub struct ErrorBuffer<E> {
    buf: E,
    elements: u32,
}

impl<E: DmaBuffer> ErrorBuffer<E> {
    /// `elements` elements over `buf` (at least `elements * 276` bytes,
    /// 64-byte aligned); every request id of the control path and of
    /// every queue must be below `elements`.
    pub fn new(buf: E, elements: u32) -> Result<Self> {
        need_len(&buf, elements as usize * ERROR_ELEMENT_BYTES)?;
        need_align(&buf, 64)?;
        if elements <= u32::from(CONTROL_IDS) {
            return Err(Invalid::RequestIds {
                first: 0,
                slots: u32::from(CONTROL_IDS),
                max: elements,
            }
            .into());
        }
        Ok(Self { buf, elements })
    }
    /// Elements.
    #[must_use]
    pub const fn elements(&self) -> u32 {
        self.elements
    }
    /// Bus address of element 0 (what the base struct carries).
    #[must_use]
    pub fn bus_addr(&self) -> hw::BusAddr {
        self.buf.bus_addr()
    }
    /// Element `index`'s RAID header (synced), or `None` past the buffer.
    #[must_use]
    pub fn raid(&self, index: u16) -> Option<RaidErrorInfo> {
        let at = self.at(index)?;
        self.buf.sync_for_cpu(at, RAID_DATA_OFFSET);
        Some(RaidErrorInfo::parse(&Region {
            d: &self.buf,
            at,
            len: RAID_DATA_OFFSET,
        }))
    }
    /// Element `index`'s AIO header (synced), or `None` past the buffer.
    #[must_use]
    pub fn aio(&self, index: u16) -> Option<AioErrorInfo> {
        let at = self.at(index)?;
        self.buf.sync_for_cpu(at, AIO_DATA_OFFSET);
        Some(AioErrorInfo::parse(&Region {
            d: &self.buf,
            at,
            len: AIO_DATA_OFFSET,
        }))
    }
    /// Copy the sense data of `e` into `out` (at most `len` bytes and 256);
    /// returns the bytes copied. Valid until the request id is reused.
    pub fn sense(&self, e: ErrorRef, len: u16, out: &mut [u8]) -> usize {
        let Some(at) = self.at(e.index) else {
            return 0;
        };
        let at = at
            + if e.aio {
                AIO_DATA_OFFSET
            } else {
                RAID_DATA_OFFSET
            };
        let n = out.len().min(usize::from(len)).min(ERROR_DATA_BYTES);
        self.buf.sync_for_cpu(at, n);
        self.buf.read_bytes(at, &mut out[..n]);
        n
    }
    /// The first `n` sense bytes as a source (synced).
    fn data(&self, at: usize, n: usize) -> Region<'_, E> {
        self.buf.sync_for_cpu(at, n);
        Region {
            d: &self.buf,
            at,
            len: n,
        }
    }
    fn at(&self, index: u16) -> Option<usize> {
        (u32::from(index) < self.elements).then_some(usize::from(index) * ERROR_ELEMENT_BYTES)
    }
    /// The buffer, for a model or test writing elements.
    pub fn buffer_mut(&mut self) -> &mut E {
        &mut self.buf
    }
    /// Give the buffer back.
    pub fn into_buffer(self) -> E {
        self.buf
    }
}

/// What a queue needs from its controller, from
/// [`Controller::geometry`](crate::ctrl::Controller::geometry).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Geometry {
    /// Elements per inbound queue (`num_elements_per_iq`).
    pub iq_elements: u32,
    /// Elements of the outbound queue (`num_elements_per_oq`).
    pub oq_elements: u32,
    /// Descriptors one IU carries (`max_sg_per_iu`).
    pub max_sg_per_iu: u32,
    /// `multi_lun_device_supported`: an AIO IU carries the LUN.
    pub multi_lun: bool,
}

impl Geometry {
    /// The memory layout of a queue of `slots` request slots with
    /// `chain_sgs` chained descriptors each.
    #[must_use]
    pub const fn layout(&self, slots: u32, chain_sgs: u32) -> GroupLayout {
        GroupLayout {
            iq_elements: self.iq_elements,
            oq_elements: self.oq_elements,
            slots,
            chain_sgs,
        }
    }
}

/// A device and LUN (the nexus a LUN reset targets).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Nexus {
    /// The device's CISS address.
    pub addr: LunAddr,
    /// The LUN within it (`scmd->device->lun`).
    pub lun: u8,
    /// A physical device (a TMF carries the LUN only for those).
    pub physical: bool,
}

/// Which path a command takes (`pqi_scsi_queue_command()`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Path {
    /// The RAID path: the firmware's RAID stack, by CISS address.
    Raid {
        /// `request->timeout` in seconds for a physical device
        /// (`ADJUST_SECS_TIMEOUT_VALUE(rq->timeout / HZ)`), 0 for a volume.
        timeout: u32,
    },
    /// The AIO path straight to a drive, by AIO handle.
    Aio {
        /// `device->aio_handle`.
        handle: u32,
    },
}

/// One SCSI command and its data.
#[derive(Debug, Clone, Copy)]
pub struct Request<'a> {
    /// The device and LUN.
    pub nexus: Nexus,
    /// The path.
    pub path: Path,
    /// CDB, direction and data length.
    pub command: Command,
    /// The data buffer's segments.
    pub data: &'a [Segment],
    /// `command_priority` (`pqi_is_io_high_priority()`).
    pub high_priority: bool,
}

impl<'a> Request<'a> {
    /// Linux's path choice for `device` (`pqi_scsi_queue_command()` without
    /// RAID bypass): a physical drive with AIO enabled goes by its handle,
    /// everything else on the RAID path; a physical device's RAID IU
    /// carries the firmware timeout for `timeout_secs`.
    #[must_use]
    pub fn to(
        device: &Device,
        lun: u8,
        timeout_secs: u32,
        command: Command,
        data: &'a [Segment],
    ) -> Self {
        let physical = !device.is_logical();
        let path = match device.aio_handle() {
            Some(handle) => Path::Aio { handle },
            None => Path::Raid {
                timeout: if physical {
                    crate::wire::iu::adjust_timeout(timeout_secs)
                } else {
                    0
                },
            },
        };
        Self {
            nexus: Nexus {
                addr: device.addr,
                lun,
                physical,
            },
            path,
            command,
            data,
            high_priority: false,
        }
    }
}

/// A completed command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Completion {
    /// The slot [`IoQueue::submit`] returned.
    pub tag: u8,
    /// What it means.
    pub outcome: Outcome,
    /// Where its sense data is, for [`ErrorBuffer::sense`].
    pub error: Option<ErrorRef>,
}

/// A created group's queue ids and index registers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Created {
    /// The RAID path IQ's id.
    pub raid_iq: u16,
    /// The AIO path IQ's id.
    pub aio_iq: u16,
    /// The OQ's id.
    pub oq: u16,
    /// The RAID IQ's producer index register offset.
    pub raid_pi: usize,
    /// The AIO IQ's producer index register offset.
    pub aio_pi: usize,
    /// The OQ's consumer index register offset.
    pub oq_ci: usize,
}

/// Where a queue is, for moving it between contexts:
/// [`IoQueue::state`] takes it, [`IoQueue::from_parts`] puts it back.
/// Indices and register offsets only; each outstanding command's record
/// is in the queue's memory.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueState {
    /// The RAID IQ's producer index.
    pub raid_pi: u32,
    /// The AIO IQ's producer index.
    pub aio_pi: u32,
    /// The OQ's consumer index.
    pub oq_ci: u32,
    /// Outstanding slots.
    pub outstanding: u64,
    /// The queue's creation on the controller.
    pub created: Option<Created>,
    /// Why the queue stopped, if the firmware broke its protocol.
    pub fault: Option<ShutdownReason>,
    /// Responses consumed (wrapping).
    pub progress: u32,
}

/// One queue group. See the [module docs](self).
pub struct IoQueue<M, D> {
    regs: M,
    mem: D,
    layout: GroupLayout,
    geo: Geometry,
    raid: Inbound,
    aio: Inbound,
    oq: Outbound,
    created: Option<Created>,
    vector: u16,
    first_id: u16,
    tags: TagSet<u64>,
    fault: Option<ShutdownReason>,
    progress: u32,
}

const REC_AIO: u8 = 1;

impl<M: Mmio, D: DmaBuffer> IoQueue<M, D> {
    /// A queue of `slots` request slots (ids `first_id..first_id + slots`)
    /// with `chain_sgs` chained descriptors each, its completions on MSI-X
    /// `vector`, over `mem` of [`GroupLayout::bytes`] (64-byte aligned).
    /// Writes nothing; [`Controller::create_queue_group`](crate::ctrl::Controller::create_queue_group)
    /// creates it on the controller.
    pub fn new(
        regs: M,
        mem: D,
        geo: &Geometry,
        slots: u32,
        chain_sgs: u32,
        vector: u16,
        first_id: u16,
    ) -> Result<Self> {
        if slots == 0 || slots > MAX_SLOTS {
            return Err(Invalid::Slots {
                slots,
                max: MAX_SLOTS,
            }
            .into());
        }
        if first_id < CONTROL_IDS || u32::from(first_id) + slots > u32::from(u16::MAX) {
            return Err(Invalid::RequestIds {
                first: first_id,
                slots,
                max: u32::from(u16::MAX),
            }
            .into());
        }
        if geo.iq_elements < 2 || geo.oq_elements < 2 {
            return Err(Invalid::Elements {
                have: geo.iq_elements.min(geo.oq_elements),
                max: 2,
            }
            .into());
        }
        let layout = geo.layout(slots, chain_sgs);
        need_len(&mem, layout.bytes())?;
        need_align(&mem, 64)?;
        Ok(Self {
            regs,
            mem,
            layout,
            geo: *geo,
            raid: Inbound::new(
                geo.iq_elements,
                IQ_ELEMENT_BYTES,
                layout.raid_iq(),
                layout.raid_ci(),
            ),
            aio: Inbound::new(
                geo.iq_elements,
                IQ_ELEMENT_BYTES,
                layout.aio_iq(),
                layout.aio_ci(),
            ),
            oq: Outbound::new(
                geo.oq_elements,
                OQ_ELEMENT_BYTES,
                layout.oq(),
                layout.oq_pi(),
            ),
            created: None,
            vector,
            first_id,
            tags: TagSet::with_count(slots),
            fault: None,
            progress: 0,
        })
    }

    /// The layout.
    #[must_use]
    pub const fn layout(&self) -> &GroupLayout {
        &self.layout
    }
    /// The geometry it was built with.
    #[must_use]
    pub const fn geometry(&self) -> &Geometry {
        &self.geo
    }
    /// The MSI-X vector of its completions.
    #[must_use]
    pub const fn vector(&self) -> u16 {
        self.vector
    }
    /// Its first request id.
    #[must_use]
    pub const fn first_id(&self) -> u16 {
        self.first_id
    }
    /// Request slots.
    #[must_use]
    pub const fn slots(&self) -> u32 {
        self.layout.slots
    }
    /// Its creation on the controller, if created.
    #[must_use]
    pub const fn created(&self) -> Option<Created> {
        self.created
    }
    /// Why the queue stopped: the firmware posted a producer index out of
    /// range, a response for an id that is not this queue's or not
    /// outstanding, or an IU type a command cannot get. Linux takes the
    /// controller offline with this reason
    /// ([`Controller::take_offline`](crate::ctrl::Controller::take_offline)).
    #[must_use]
    pub const fn fault(&self) -> Option<ShutdownReason> {
        self.fault
    }
    /// Responses consumed so far (wrapping): the activity count the
    /// heartbeat check compares (Linux's `num_interrupts`).
    #[must_use]
    pub const fn progress(&self) -> u32 {
        self.progress
    }
    /// Outstanding slots.
    #[inline]
    #[must_use]
    pub fn outstanding(&self) -> u64 {
        self.tags.reserved()
    }
    /// Is `tag` outstanding?
    #[must_use]
    pub fn is_outstanding(&self, tag: u8) -> bool {
        u32::from(tag) < self.layout.slots && self.tags.is_reserved(tag)
    }

    /// Bus addresses for the admin requests that create the group: the
    /// RAID IQ's elements and consumer index, the AIO IQ's, the OQ's
    /// elements and producer index.
    pub(crate) fn bus_layout(&self) -> [u64; 6] {
        let b = self.mem.bus_addr().0;
        let l = &self.layout;
        [
            b + l.raid_iq() as u64,
            b + l.raid_ci() as u64,
            b + l.aio_iq() as u64,
            b + l.aio_ci() as u64,
            b + l.oq() as u64,
            b + l.oq_pi() as u64,
        ]
    }

    /// Zero the indices before creation (Linux's queue memory comes
    /// zeroed from `dma_alloc_coherent()`).
    pub(crate) fn prepare(&mut self) {
        self.raid.reset(&mut self.mem);
        self.aio.reset(&mut self.mem);
        self.oq.reset(&mut self.mem);
        self.fault = None;
    }

    pub(crate) fn set_created(&mut self, c: Created) {
        self.raid.created(Reg::new(c.raid_pi));
        self.aio.created(Reg::new(c.aio_pi));
        self.oq.created(Reg::new(c.oq_ci));
        self.created = Some(c);
    }

    pub(crate) fn set_deleted(&mut self) {
        self.raid.deleted();
        self.aio.deleted();
        self.oq.deleted();
        self.created = None;
    }

    /// Have the firmware consumed both inbound queues
    /// (`pqi_nonempty_inbound_queue_count()` is zero for this group)?
    #[inline]
    pub fn inbound_drained(&self) -> bool {
        self.raid.drained(&self.mem) && self.aio.drained(&self.mem)
    }

    /// Build `req`'s IU on a free slot and post it on its path's inbound
    /// queue. Never waits. [`Invalid::Busy`] when the inbound queue has
    /// no room (retry after completions), [`Invalid::QueueFull`] when no
    /// slot is free.
    #[inline]
    pub fn submit<B: Barrier + ?Sized>(&mut self, b: &B, req: &Request<'_>) -> Result<u8> {
        let Some(c) = self.created else {
            return Err(Invalid::NotCreated.into());
        };
        if let Some(r) = self.fault {
            return Err(Fault::Offline { reason: r }.into());
        }
        if req.command.cdb.len > 16 {
            return Err(Invalid::CdbLength(req.command.cdb.len).into());
        }
        let list = SgList::new(req.data.len() as u32, self.geo.max_sg_per_iu);
        if list.in_chain() > self.layout.chain_sgs {
            return Err(Invalid::TooManySegments {
                have: req.data.len(),
                max: (list.data_in_iu() + self.layout.chain_sgs) as usize,
            }
            .into());
        }
        let Some(tag) = self.tags.reserve() else {
            return Err(Invalid::QueueFull.into());
        };
        let id = self.first_id + u16::from(tag);
        let chain = self.layout.chain(u32::from(tag));
        let chain_bus = self.mem.bus_addr().0 + chain as u64;
        if list.chained() {
            for j in 0..list.in_chain() {
                let d = list.chain_descriptor(req.data, j).encode();
                self.mem.write_bytes(chain + j as usize * 16, &d);
            }
            self.mem
                .sync_for_device(chain, list.in_chain() as usize * 16);
        }
        let aio = matches!(req.path, Path::Aio { .. });
        self.write_record(tag, req.nexus, aio, req.command.data_len);
        let head = match req.path {
            Path::Raid { timeout } => RaidRequest {
                lun: req.nexus.addr,
                ml_lun: req.nexus.lun,
                cdb: req.command.cdb,
                direction: Direction::raid(req.command.direction),
                buffer_length: req.command.data_len,
                high_priority: req.high_priority,
                timeout,
                driver_flags: 0,
            }
            .head(id, c.oq, list),
            Path::Aio { handle } => AioRequest {
                handle,
                lun: if self.geo.multi_lun {
                    u64::from(req.nexus.lun) << 8
                } else {
                    0
                },
                cdb: req.command.cdb,
                direction: Direction::aio(req.command.direction),
                buffer_length: req.command.data_len,
                high_priority: req.high_priority,
                encryption: None,
            }
            .head(id, c.oq, list),
        };
        let iu = PathIu {
            head,
            segs: req.data,
            list,
            chain: chain_bus,
        };
        let q = if aio { &mut self.aio } else { &mut self.raid };
        match q.post(&mut self.mem, &iu) {
            Ok(_) => {}
            Err(PostError::Full) => {
                self.tags.release(tag);
                return Err(Invalid::Busy.into());
            }
            Err(PostError::BadConsumer(ci)) => {
                self.tags.release(tag);
                return Err(Fault::ConsumerIndex {
                    ci,
                    elements: self.geo.iq_elements,
                }
                .into());
            }
        }
        q.ring(b, &self.regs);
        Ok(tag)
    }

    fn write_record(&mut self, tag: u8, n: Nexus, aio: bool, len: u32) {
        let mut r = [0u8; TAG_RECORD_BYTES];
        r[..8].copy_from_slice(&n.addr.0);
        r[8] = n.lun;
        r[9] = if aio { REC_AIO } else { 0 } | u8::from(n.physical) << 1;
        r[12..16].copy_from_slice(&len.to_le_bytes());
        let at = self.layout.record(u32::from(tag));
        self.mem.write_bytes(at, &r);
        self.mem.sync_for_device(at, TAG_RECORD_BYTES);
    }

    fn record(&self, tag: u8) -> (Nexus, bool, u32) {
        let at = self.layout.record(u32::from(tag));
        self.mem.sync_for_cpu(at, TAG_RECORD_BYTES);
        let mut r = [0u8; TAG_RECORD_BYTES];
        self.mem.read_bytes(at, &mut r);
        (
            Nexus {
                addr: LunAddr([r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7]]),
                lun: r[8],
                physical: r[9] & 2 != 0,
            },
            r[9] & REC_AIO != 0,
            u32::from_le_bytes([r[12], r[13], r[14], r[15]]),
        )
    }

    /// The nexus an outstanding `tag` was submitted to.
    #[must_use]
    pub fn nexus(&self, tag: u8) -> Option<Nexus> {
        self.is_outstanding(tag).then(|| self.record(tag).0)
    }

    /// Outstanding slots whose command went to `n.addr`, LUN `n.lun`
    /// (Linux's per-device `scsi_cmds_outstanding[lun]`).
    #[must_use]
    pub fn outstanding_for(&self, n: Nexus) -> u64 {
        let mut m = self.tags.reserved();
        let mut out = 0u64;
        while m != 0 {
            let tag = m.trailing_zeros() as u8;
            m &= m - 1;
            let (r, _, _) = self.record(tag);
            if r.addr == n.addr && r.lun == n.lun {
                out |= 1 << tag;
            }
        }
        out
    }

    /// Reap the outbound queue (`pqi_process_io_intr()`): yields each
    /// completed command and frees its slot; dropping the iterator stores
    /// the consumer index. A protocol violation stops the scan and sets
    /// [`fault`](Self::fault).
    #[inline]
    pub fn completions<'a, B: Barrier + ?Sized, E: DmaBuffer>(
        &'a mut self,
        b: &'a B,
        errors: &'a ErrorBuffer<E>,
    ) -> Completions<'a, M, D, E> {
        let pi = if self.fault.is_some() || self.created.is_none() {
            self.oq.ci()
        } else if let Ok(pi) = self.oq.producer(b, &self.mem) {
            pi
        } else {
            self.fault = Some(ShutdownReason::IoPiOutOfRange);
            self.oq.ci()
        };
        Completions {
            q: self,
            errors,
            pi,
            moved: false,
        }
    }

    /// Free every outstanding slot (the controller went offline:
    /// `pqi_fail_all_outstanding_requests()` completes each with
    /// `DID_NO_CONNECT`, [`Outcome::NO_CONNECT`]); returns them.
    pub fn abandon(&mut self) -> u64 {
        self.tags.take_all()
    }

    /// Where the queue is: what [`from_parts`](Self::from_parts) needs,
    /// with [`into_buffer`](Self::into_buffer), to rebuild it in another
    /// context. Reads no memory and no register.
    #[must_use]
    pub fn state(&self) -> QueueState {
        QueueState {
            raid_pi: self.raid.pi(),
            aio_pi: self.aio.pi(),
            oq_ci: self.oq.ci(),
            outstanding: self.tags.reserved(),
            created: self.created,
            fault: self.fault,
            progress: self.progress,
        }
    }

    /// Reassemble a queue from its memory, a register handle, the shape it
    /// was built with and a [`state`](Self::state) taken elsewhere.
    /// Touches neither memory nor registers. Fails as [`new`](Self::new)
    /// does, or with [`Invalid::QueueState`] for a state no queue of this
    /// shape can be in.
    #[allow(clippy::too_many_arguments)]
    pub fn from_parts(
        regs: M,
        mem: D,
        geo: &Geometry,
        slots: u32,
        chain_sgs: u32,
        vector: u16,
        first_id: u16,
        state: QueueState,
    ) -> Result<Self> {
        let mut q = Self::new(regs, mem, geo, slots, chain_sgs, vector, first_id)?;
        if !state.fits(geo, slots) {
            return Err(Invalid::QueueState.into());
        }
        if let Some(c) = state.created {
            q.set_created(c);
        }
        // In range (checked by `fits`), so none of these can fail.
        let ok =
            q.raid.set_pi(state.raid_pi) && q.aio.set_pi(state.aio_pi) && q.oq.set_ci(state.oq_ci);
        debug_assert!(ok);
        q.tags = crate::io::restore_tags(slots, state.outstanding);
        q.fault = state.fault;
        q.progress = state.progress;
        Ok(q)
    }

    /// The memory, for a test or bench standing in for the firmware.
    pub fn buffer_mut(&mut self) -> &mut D {
        &mut self.mem
    }

    /// Give the memory back.
    pub fn into_buffer(self) -> D {
        self.mem
    }
}

impl QueueState {
    /// Can a queue of `slots` over `geo` be in this state: every index
    /// inside its queue, every outstanding slot a slot?
    #[must_use]
    pub const fn fits(&self, geo: &Geometry, slots: u32) -> bool {
        let usable = if slots >= 64 {
            u64::MAX
        } else {
            (1u64 << slots) - 1
        };
        self.raid_pi < geo.iq_elements
            && self.aio_pi < geo.iq_elements
            && self.oq_ci < geo.oq_elements
            && self.outstanding & !usable == 0
    }
}

/// The tag set of a queue of `slots` with `outstanding` reserved (those
/// of them that are slots).
#[must_use]
pub fn restore_tags(slots: u32, outstanding: u64) -> TagSet<u64> {
    let mut tags: TagSet<u64> = TagSet::with_count(slots);
    for tag in 0..64 {
        if outstanding & (1 << tag) != 0 {
            // Does nothing for a tag that is no slot.
            tags.reserve_tag(tag);
        }
    }
    tags
}

/// The outbound queue scan [`IoQueue::completions`] returns.
pub struct Completions<'a, M: Mmio, D: DmaBuffer, E: DmaBuffer> {
    q: &'a mut IoQueue<M, D>,
    errors: &'a ErrorBuffer<E>,
    pi: u32,
    moved: bool,
}

impl<M: Mmio, D: DmaBuffer, E: DmaBuffer> Iterator for Completions<'_, M, D, E> {
    type Item = Completion;

    #[inline]
    fn next(&mut self) -> Option<Completion> {
        let q = &mut *self.q;
        if q.fault.is_some() {
            return None;
        }
        let at = q.oq.next(&q.mem, self.pi)?;
        self.moved = true;
        q.progress = q.progress.wrapping_add(1);
        let r = Response::parse(&Region {
            d: &q.mem,
            at,
            len: OQ_ELEMENT_BYTES,
        });
        let Some(tag) = r
            .request_id
            .checked_sub(q.first_id)
            .filter(|t| u32::from(*t) < q.layout.slots)
        else {
            q.fault = Some(ShutdownReason::InvalidReqId);
            return None;
        };
        let tag = tag as u8;
        if !q.tags.is_reserved(tag) {
            q.fault = Some(ShutdownReason::UnmatchedReqId);
            return None;
        }
        let (_, aio, len) = q.record(tag);
        let (outcome, error) = match r.iu_type {
            PQI_RESPONSE_IU_RAID_PATH_IO_SUCCESS | PQI_RESPONSE_IU_AIO_PATH_IO_SUCCESS => {
                (Outcome::GOOD, None)
            }
            PQI_RESPONSE_IU_RAID_PATH_IO_ERROR => {
                let e = ErrorRef {
                    index: r.word10,
                    aio: false,
                };
                match self.errors.raid(r.word10) {
                    Some(info) => {
                        let n = usize::from(info.data_len());
                        let at = usize::from(r.word10) * ERROR_ELEMENT_BYTES + RAID_DATA_OFFSET;
                        let sense = self.errors.data(at, n);
                        (raid_outcome(&info, &sense, len), Some(e))
                    }
                    None => (bad_index(), None),
                }
            }
            PQI_RESPONSE_IU_AIO_PATH_IO_ERROR => match self.errors.aio(r.word10) {
                Some(info) => (
                    aio_outcome(&info, len, false),
                    Some(ErrorRef {
                        index: r.word10,
                        aio: true,
                    }),
                ),
                None => (bad_index(), None),
            },
            PQI_RESPONSE_IU_AIO_PATH_DISABLED if aio => (Outcome::AIO_DISABLED, None),
            _ => {
                q.fault = Some(ShutdownReason::UnexpectedIuType);
                return None;
            }
        };
        q.tags.release(tag);
        Some(Completion {
            tag,
            outcome,
            error,
        })
    }
}

/// An error index past the error buffer: the command failed, its details
/// are lost.
const fn bad_index() -> Outcome {
    Outcome {
        host: crate::wire::Host::Error,
        ..Outcome::GOOD
    }
}

impl<M: Mmio, D: DmaBuffer, E: DmaBuffer> Drop for Completions<'_, M, D, E> {
    fn drop(&mut self) {
        if self.moved {
            // linux: writel(oq_ci, queue_group->oq_ci)
            self.q.oq.release(&self.q.regs);
        }
    }
}

impl<M, D> core::fmt::Debug for IoQueue<M, D> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("IoQueue")
            .field("layout", &self.layout)
            .field("created", &self.created)
            .field("first_id", &self.first_id)
            .field("outstanding", &self.tags.reserved())
            .field("fault", &self.fault)
            .finish_non_exhaustive()
    }
}
