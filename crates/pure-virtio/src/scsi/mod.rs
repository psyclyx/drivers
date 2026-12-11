//! virtio-scsi (VIRTIO 1.2 §5.6; Linux `drivers/scsi/virtio_scsi.c`): the
//! configuration `virtscsi_probe()` reads and `virtscsi_init()` writes, the
//! request chain of `__virtscsi_add_cmd()`, the response of
//! `virtscsi_complete_cmd()`, task management on the control queue
//! (`virtscsi_tmf()`), the event queue (`virtscsi_kick_event()`,
//! `virtscsi_handle_event()`). The SCSI commands themselves are the
//! transport-independent [`pure_scsi`] crate, re-exported here.
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `virtio_scsi_cmd_req`/`resp`, TMF and AN messages, `virtio_scsi_event`, LUN addressing, config offsets |
//! | [`pure_scsi`] | the SCSI commands (`INQUIRY`, `READ CAPACITY`, `READ`/`WRITE`, ...) and their reply decoders |
//! | here | [`ScsiDevice`], [`Request`], [`ReqBuf`], [`submit`], [`exec`], [`control`], [`event`] |
//!
//! Queue layout (`virtscsi_init()`): control 0, event 1, request queues
//! from `VIRTIO_SCSI_VQ_BASE` = 2, one per `num_queues`. Each request
//! queue is an independently owned [`Virtqueue`] (one blk-mq hardware
//! queue each in Linux).

pub mod wire;

pub use pure_scsi;

use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, Segment, flags};

use crate::ctrl::{Controller, Timeouts};
use crate::error::{Error, Invalid, Wait};
use crate::features::Features;
use crate::pci::{Kind, Transport};
use crate::ring::{AddError, Slot, Virtqueue};
use crate::scsi::wire::{
    ATTR_SIMPLE, CDB_SIZE, CmdReq, CmdResp, Lun, REQ_LEN, RESP_HDR_LEN, RESP_LEN, SENSE_SIZE,
    config,
};

flags! {
    /// `VIRTIO_SCSI_F_*` as a set.
    pub struct ScsiFeatures(u64) {
        /// Bidirectional requests.
        INOUT = 0, "VIRTIO_SCSI_F_INOUT";
        /// Hot plug and unplug events.
        HOTPLUG = 1, "VIRTIO_SCSI_F_HOTPLUG";
        /// Parameter change events.
        CHANGE = 2, "VIRTIO_SCSI_F_CHANGE";
        /// T10 protection information.
        T10_PI = 3, "VIRTIO_SCSI_F_T10_PI";
    }
}

impl From<ScsiFeatures> for Features {
    fn from(f: ScsiFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for ScsiFeatures {
    fn from(f: Features) -> Self {
        ScsiFeatures(f.device().0)
    }
}

impl ScsiFeatures {
    /// `features[]` of `virtio_scsi.c` (with `CONFIG_BLK_DEV_INTEGRITY`).
    pub const LINUX: Self = Self(Self::HOTPLUG.0 | Self::CHANGE.0 | Self::T10_PI.0);
    /// What this crate implements: the events (no protection information).
    pub const SUPPORTED: Self = Self(Self::HOTPLUG.0 | Self::CHANGE.0);
}

/// The features to ask for.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    ScsiFeatures::SUPPORTED.into()
}

/// The control queue (`ctrl_vq`, `"control"`).
pub const CTRL_QUEUE: u16 = 0;
/// The event queue (`event_vq`, `"event"`).
pub const EVENT_QUEUE: u16 = 1;
/// `VIRTIO_SCSI_VQ_BASE`: the first request queue.
pub const REQ_QUEUE_BASE: u16 = 2;
/// `VIRTIO_SCSI_EVENT_LEN`: event buffers Linux keeps posted.
pub const EVENT_BUFS: usize = 8;
/// Descriptors a request takes besides its data: the request and the
/// response.
pub const HEADER_DESCRIPTORS: u32 = 2;

/// The pure state of a virtio-scsi host after `virtscsi_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScsiDevice {
    features: ScsiFeatures,
    num_queues: u32,
    seg_max: u32,
    max_sectors: u32,
    cmd_per_lun: u32,
    event_info_size: u32,
    sense_size: u32,
    cdb_size: u32,
    max_channel: u16,
    max_target: u16,
    max_lun: u32,
}

impl ScsiDevice {
    /// `virtscsi_probe()`'s configuration reads with its defaults:
    /// `num_queues ?: 1`, `seg_max ?: 1`, `max_sectors ?: 0xFFFF`,
    /// `cmd_per_lun ?: 1`. `ctrl` has passed `features_ok`.
    pub fn probe<X: Transport>(ctrl: &Controller<X>) -> Result<Self, Error> {
        let f = ScsiFeatures::from(ctrl.features());
        let (num_queues, seg_max, max_sectors, cmd_per_lun) = ctrl.read_config(|x| {
            (
                x.config_read32(config::NUM_QUEUES),
                x.config_read32(config::SEG_MAX),
                x.config_read32(config::MAX_SECTORS),
                x.config_read32(config::CMD_PER_LUN),
            )
        })?;
        let (event_info_size, sense_size, cdb_size) = ctrl.read_config(|x| {
            (
                x.config_read32(config::EVENT_INFO_SIZE),
                x.config_read32(config::SENSE_SIZE),
                x.config_read32(config::CDB_SIZE),
            )
        })?;
        let (max_channel, max_target, max_lun) = ctrl.read_config(|x| {
            (
                x.config_read16(config::MAX_CHANNEL),
                x.config_read16(config::MAX_TARGET),
                x.config_read32(config::MAX_LUN),
            )
        })?;
        Ok(Self {
            features: f,
            num_queues: if num_queues == 0 { 1 } else { num_queues },
            seg_max: if seg_max == 0 { 1 } else { seg_max },
            max_sectors: if max_sectors == 0 {
                0xffff
            } else {
                max_sectors
            },
            cmd_per_lun: if cmd_per_lun == 0 { 1 } else { cmd_per_lun },
            event_info_size,
            sense_size,
            cdb_size,
            max_channel,
            max_target,
            max_lun,
        })
    }
    /// `virtscsi_init()`: tell the device the CDB and sense sizes this
    /// driver uses (`VIRTIO_SCSI_CDB_SIZE` = 32, `VIRTIO_SCSI_SENSE_SIZE` =
    /// 96), which fix [`REQ_LEN`] and [`RESP_LEN`]. Call after the queues
    /// are set up and before `driver_ok`.
    pub fn configure<X: Transport>(&mut self, ctrl: &Controller<X>) {
        let x = ctrl.transport();
        x.config_write32(config::CDB_SIZE, CDB_SIZE as u32);
        x.config_write32(config::SENSE_SIZE, SENSE_SIZE as u32);
        self.cdb_size = CDB_SIZE as u32;
        self.sense_size = SENSE_SIZE as u32;
    }
    /// The negotiated device-type features.
    #[must_use]
    pub const fn features(&self) -> ScsiFeatures {
        self.features
    }
    /// `vscsi->num_queues`: request queues (the caller may use fewer).
    #[must_use]
    pub const fn num_queues(&self) -> u32 {
        self.num_queues
    }
    /// `shost->sg_tablesize`: data segments per request.
    #[must_use]
    pub const fn seg_max(&self) -> u32 {
        self.seg_max
    }
    /// `shost->max_sectors`.
    #[must_use]
    pub const fn max_sectors(&self) -> u32 {
        self.max_sectors
    }
    /// `shost->cmd_per_lun`: `min(cmd_per_lun, can_queue)` where
    /// `can_queue` is the request ring size.
    #[must_use]
    pub const fn cmd_per_lun(&self, ring_size: u16) -> u32 {
        if self.cmd_per_lun < ring_size as u32 {
            self.cmd_per_lun
        } else {
            ring_size as u32
        }
    }
    /// `event_info_size`.
    #[must_use]
    pub const fn event_info_size(&self) -> u32 {
        self.event_info_size
    }
    /// `sense_size` as the device has it (96 after [`configure`](Self::configure)).
    #[must_use]
    pub const fn sense_size(&self) -> u32 {
        self.sense_size
    }
    /// `cdb_size` as the device has it (32 after [`configure`](Self::configure)).
    #[must_use]
    pub const fn cdb_size(&self) -> u32 {
        self.cdb_size
    }
    /// `max_channel` (Linux uses channel 0 only).
    #[must_use]
    pub const fn max_channel(&self) -> u16 {
        self.max_channel
    }
    /// `shost->max_id`: `max_target + 1` targets.
    #[must_use]
    pub const fn num_targets(&self) -> u32 {
        self.max_target as u32 + 1
    }
    /// `max_lun`: the highest LUN per target.
    #[must_use]
    pub const fn max_lun(&self) -> u32 {
        self.max_lun
    }
    /// The virtqueue index of request queue `i` (`VIRTIO_SCSI_VQ_BASE + i`).
    pub const fn req_queue(&self, i: u32) -> Result<u16, Invalid> {
        if i < self.num_queues {
            Ok(REQ_QUEUE_BASE + i as u16)
        } else {
            Err(Invalid::QueueIndex(REQ_QUEUE_BASE.wrapping_add(i as u16)))
        }
    }
    /// Virtqueues the device has (`num_queues + VIRTIO_SCSI_VQ_BASE`).
    #[must_use]
    pub const fn num_virtqueues(&self) -> u32 {
        self.num_queues + REQ_QUEUE_BASE as u32
    }
    /// `max_segments` for a ring of `ring_size`: `seg_max` clamped so a
    /// request fits the ring with its two header descriptors.
    #[must_use]
    pub const fn max_segments(&self, ring_size: u16) -> u32 {
        let fit = (ring_size as u32).saturating_sub(HEADER_DESCRIPTORS);
        let fit = if fit == 0 { 1 } else { fit };
        if self.seg_max < fit {
            self.seg_max
        } else {
            fit
        }
    }
}

/// One SCSI request (`virtio_scsi_init_hdr()` + the CDB).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Request<'a> {
    /// The LUN.
    pub lun: Lun,
    /// The tag (free for the driver; not interpreted by the device).
    pub tag: u64,
    /// The CDB (at most `CDB_SIZE` bytes).
    pub cdb: &'a [u8],
    /// `VIRTIO_SCSI_S_SIMPLE` unless the caller wants otherwise.
    pub task_attr: u8,
}

impl<'a> Request<'a> {
    /// A simple-attribute request.
    #[must_use]
    pub const fn new(lun: Lun, tag: u64, cdb: &'a [u8]) -> Self {
        Self {
            lun,
            tag,
            cdb,
            task_attr: ATTR_SIMPLE,
        }
    }
    /// The header.
    #[must_use]
    pub const fn header(&self) -> CmdReq {
        CmdReq {
            lun: self.lun,
            tag: self.tag,
            task_attr: self.task_attr,
            prio: 0,
            crn: 0,
        }
    }
}

/// The caller's per-request area: the request (51 bytes) then the
/// response (108 bytes), in one buffer (`struct virtio_scsi_cmd`'s `req`
/// and `resp`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReqBuf {
    /// Offset of the request within the buffer.
    pub offset: usize,
}

impl ReqBuf {
    /// Bytes one area needs.
    pub const LEN: usize = REQ_LEN + RESP_LEN;
    /// Offset of the response within the buffer.
    #[must_use]
    pub const fn response_offset(&self) -> usize {
        self.offset + REQ_LEN
    }
    /// Write the request, poison the response's `response` byte (`0xff`, no
    /// such code, so "never answered" is distinguishable from `OK`), sync,
    /// and return the request and response segments.
    pub fn stage<D: DmaBuffer>(
        &self,
        buf: &mut D,
        req: &Request<'_>,
    ) -> Result<(Segment, Segment), Invalid> {
        if buf.len() < self.offset + Self::LEN {
            return Err(Invalid::BufferTooSmall {
                need: self.offset + Self::LEN,
                have: buf.len(),
            });
        }
        let bytes = req.header().encode(req.cdb)?;
        buf.write_bytes(self.offset, &bytes);
        buf.zero(self.response_offset(), RESP_HDR_LEN);
        buf.write_u8(self.response_offset() + 11, !0);
        buf.sync_for_device(self.offset, Self::LEN);
        Ok((
            Segment::new(buf.bus_addr_at(self.offset), REQ_LEN as u32),
            Segment::new(buf.bus_addr_at(self.response_offset()), RESP_LEN as u32),
        ))
    }
    /// The response header the device wrote.
    pub fn response<D: DmaBuffer>(&self, buf: &D) -> CmdResp {
        buf.sync_for_cpu(self.response_offset(), RESP_HDR_LEN);
        let mut b = [0u8; RESP_HDR_LEN];
        buf.read_bytes(self.response_offset(), &mut b);
        CmdResp::decode(&b)
    }
    /// The sense bytes of a response, into `out`; returns how many
    /// (`virtscsi_complete_cmd()`: `min(sense_len, SENSE_SIZE)`).
    pub fn sense<D: DmaBuffer>(&self, buf: &D, resp: &CmdResp, out: &mut [u8]) -> usize {
        let n = resp.sense_bytes().min(out.len());
        buf.sync_for_cpu(self.response_offset() + RESP_HDR_LEN, n);
        buf.read_bytes(self.response_offset() + RESP_HDR_LEN, &mut out[..n]);
        n
    }
}

/// One request and its data (`struct scsi_cmnd`'s CDB and scatterlist, as
/// `__virtscsi_add_cmd()` lays them out).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer<'a> {
    /// The request.
    pub req: Request<'a>,
    /// Data the device reads (`DMA_TO_DEVICE`).
    pub data_out: &'a [Segment],
    /// Data the device writes (`DMA_FROM_DEVICE`).
    pub data_in: &'a [Segment],
}

impl<'a> Transfer<'a> {
    /// A request with no data.
    #[must_use]
    pub const fn new(req: Request<'a>) -> Self {
        Self {
            req,
            data_out: &[],
            data_in: &[],
        }
    }
    /// A request that reads from the device.
    #[must_use]
    pub const fn read(req: Request<'a>, data_in: &'a [Segment]) -> Self {
        Self {
            req,
            data_out: &[],
            data_in,
        }
    }
    /// A request that writes to the device.
    #[must_use]
    pub const fn write(req: Request<'a>, data_out: &'a [Segment]) -> Self {
        Self {
            req,
            data_out,
            data_in: &[],
        }
    }
}

/// Queue one request without kicking (`__virtscsi_add_cmd()`): stage it in
/// `area`, add the chain `[req][data_out...]` out, `[resp][data_in...]`
/// in. A request with both directions needs `VIRTIO_SCSI_F_INOUT`
/// (Linux never issues one). `scratch` must hold `data_out.len() +
/// data_in.len() + 2` segments.
#[inline]
pub fn submit<H: Hal, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &H,
    area: &ReqBuf,
    buf: &mut D,
    xfer: &Transfer<'_>,
    token: T,
    scratch: &mut [Segment],
) -> Result<Slot, AddError> {
    let (r, resp) = area.stage(buf, &xfer.req)?;
    let (data_out, data_in) = (xfer.data_out, xfer.data_in);
    let n = data_out.len() + data_in.len() + 2;
    if n > scratch.len() {
        return Err(Invalid::TooManySegments {
            have: (data_out.len() + data_in.len()) as u32,
            max: (scratch.len() - 2) as u32,
        }
        .into());
    }
    scratch[0] = r;
    scratch[1..=data_out.len()].copy_from_slice(data_out);
    let n_out = 1 + data_out.len();
    scratch[n_out] = resp;
    scratch[n_out + 1..n].copy_from_slice(data_in);
    let (out, inp) = scratch[..n].split_at(n_out);
    vq.add(hal, out, inp, token)
}

/// Issue one request and wait for it (what `scsi_execute_cmd()` does for
/// `sd`'s probe commands): submit, kick, poll the queue for the used entry
/// with `token` (bounded by `Timeouts::request`), decode the response. A
/// `response` other than `OK` is [`Error::Scsi`]; the SCSI `status` and
/// sense are the caller's to read (`CHECK CONDITION` is a successful
/// transport). The queue must carry nothing else; data may have up to 30
/// segments in all.
pub async fn exec<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
    hal: &H,
    vq: &mut Q,
    area: &ReqBuf,
    buf: &mut D,
    xfer: &Transfer<'_>,
    token: T,
    timeouts: &Timeouts,
) -> Result<CmdResp, Error> {
    let mut scratch = [Segment::default(); 32];
    match submit(vq, hal, area, buf, xfer, token, &mut scratch) {
        Ok(_) => {}
        Err(AddError::Full { .. }) => return Err(Error::QueueUnavailable { index: vq.index() }),
        Err(AddError::Invalid(i)) => return Err(i.into()),
        Err(AddError::Broken(f)) => return Err(f.into()),
    }
    vq.kick(hal);
    let r = wait_for(hal, timeouts.request, timeouts.request_poll, || {
        if let Some(f) = vq.fault() {
            return Some(Err(Error::QueueBroken(f)));
        }
        match vq.poll_used(hal) {
            Some(u) if u.token == token => Some(Ok(())),
            _ => None,
        }
    })
    .await;
    match r {
        Ok(Ok(())) => {}
        Ok(Err(e)) => return Err(e),
        Err(t) => return Err(Error::timed_out(Wait::Request, t)),
    }
    let resp = area.response(buf);
    if resp.response().is_ok() {
        Ok(resp)
    } else {
        Err(Error::Scsi(resp.response()))
    }
}

/// The control queue: task management (`virtscsi_tmf()`,
/// `virtscsi_device_reset()`, `virtscsi_abort()`) and asynchronous
/// notification.
pub mod control {
    use pure_hw::wait::wait_for;
    use pure_hw::{DmaBuffer, Hal, Segment};

    use crate::ctrl::Timeouts;
    use crate::error::{Error, Invalid, Wait};
    use crate::ring::{AddError, Virtqueue};
    use crate::scsi::wire::{
        AN_REQ_LEN, AN_RESP_LEN, AnReq, AnResp, Lun, Response, TMF_LOGICAL_UNIT_RESET, TMF_REQ_LEN,
        TMF_RESP_LEN, TmfReq,
    };

    /// Bytes a control-command area needs (TMF or AN request and response).
    pub const LEN: usize = TMF_REQ_LEN + AN_RESP_LEN;

    /// `virtscsi_device_reset()`: a `LOGICAL_UNIT_RESET` for `lun`.
    #[must_use]
    pub const fn logical_unit_reset(lun: Lun) -> TmfReq {
        TmfReq {
            subtype: TMF_LOGICAL_UNIT_RESET,
            lun,
            tag: 0,
        }
    }
    /// `virtscsi_abort()`: an `ABORT_TASK` for the request tagged `tag`.
    #[must_use]
    pub const fn abort_task(lun: Lun, tag: u64) -> TmfReq {
        TmfReq {
            subtype: crate::scsi::wire::TMF_ABORT_TASK,
            lun,
            tag,
        }
    }

    /// Send `req` at `offset` of `buf` with a `resp_len`-byte response
    /// after it, and wait for it.
    async fn roundtrip<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        hal: &H,
        cvq: &mut Q,
        buf: &mut D,
        offset: usize,
        (req, resp_len): (&[u8], usize),
        token: T,
        timeouts: &Timeouts,
    ) -> Result<(), Error> {
        if buf.len() < offset + LEN {
            return Err(Invalid::BufferTooSmall {
                need: offset + LEN,
                have: buf.len(),
            }
            .into());
        }
        buf.write_bytes(offset, req);
        buf.zero(offset + req.len(), resp_len);
        buf.sync_for_device(offset, req.len() + resp_len);
        let out = Segment::new(buf.bus_addr_at(offset), req.len() as u32);
        let inp = Segment::new(buf.bus_addr_at(offset + req.len()), resp_len as u32);
        match cvq.add(hal, &[out], &[inp], token) {
            Ok(_) => {}
            Err(AddError::Full { .. }) => {
                return Err(Error::QueueUnavailable { index: cvq.index() });
            }
            Err(AddError::Invalid(i)) => return Err(i.into()),
            Err(AddError::Broken(f)) => return Err(f.into()),
        }
        cvq.kick(hal);
        let r = wait_for(hal, timeouts.ctrl_cmd, timeouts.ctrl_cmd_poll, || {
            if let Some(f) = cvq.fault() {
                return Some(Err(Error::QueueBroken(f)));
            }
            match cvq.poll_used(hal) {
                Some(u) if u.token == token => Some(Ok(())),
                _ => None,
            }
        })
        .await;
        match r {
            Ok(Ok(())) => {}
            Ok(Err(e)) => return Err(e),
            Err(t) => return Err(Error::timed_out(Wait::CtrlCommand, t)),
        }
        buf.sync_for_cpu(offset + req.len(), resp_len);
        Ok(())
    }

    /// `virtscsi_tmf()`: send `req` on the control queue, wait for the
    /// one-byte response (bounded by `Timeouts::ctrl_cmd`; Linux waits
    /// unbounded). `OK` or `FUNCTION_SUCCEEDED` is success; anything else
    /// is [`Error::Scsi`]. The spec guarantees every request the TMF
    /// concerns has completed when the response arrives; the caller polls
    /// its request queues once (`virtscsi_poll_requests()`).
    pub async fn tmf<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        hal: &H,
        cvq: &mut Q,
        buf: &mut D,
        offset: usize,
        req: &TmfReq,
        token: T,
        timeouts: &Timeouts,
    ) -> Result<Response, Error> {
        roundtrip(
            hal,
            cvq,
            buf,
            offset,
            (&req.encode(), TMF_RESP_LEN),
            token,
            timeouts,
        )
        .await?;
        let r = Response::from_u8(buf.read_u8(offset + TMF_REQ_LEN));
        if r.tmf_succeeded() {
            Ok(r)
        } else {
            Err(Error::Scsi(r))
        }
    }

    /// An asynchronous-notification query or subscription (VIRTIO 1.2
    /// §5.6.6.3; Linux does not issue these). Returns the events the
    /// device will deliver; a `response` other than `OK` is [`Error::Scsi`].
    pub async fn async_notify<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
        hal: &H,
        cvq: &mut Q,
        buf: &mut D,
        offset: usize,
        req: &AnReq,
        token: T,
        timeouts: &Timeouts,
    ) -> Result<AnResp, Error> {
        roundtrip(
            hal,
            cvq,
            buf,
            offset,
            (&req.encode(), AN_RESP_LEN),
            token,
            timeouts,
        )
        .await?;
        let mut b = [0u8; AN_RESP_LEN];
        buf.read_bytes(offset + AN_REQ_LEN, &mut b);
        let resp = AnResp::decode(&b);
        if Response::from_u8(resp.response).is_ok() {
            Ok(resp)
        } else {
            Err(Error::Scsi(Response::from_u8(resp.response)))
        }
    }
}

/// The event queue (`virtscsi_kick_event_all()`, `virtscsi_handle_event()`).
pub mod event {
    use pure_hw::{DmaBuffer, Hal, Segment};

    use crate::error::Invalid;
    use crate::ring::{AddError, Slot, Virtqueue};
    use crate::scsi::wire::{EVENT_LEN, Event};

    /// `virtscsi_kick_event()`: post one 16-byte in-buffer. `seg.len` must
    /// be [`EVENT_LEN`]. The caller kicks.
    #[inline]
    pub fn post<H: Hal, T: Copy, Q: Virtqueue<T>>(
        vq: &mut Q,
        hal: &H,
        seg: Segment,
        token: T,
    ) -> Result<Slot, AddError> {
        if seg.len != EVENT_LEN as u32 {
            return Err(Invalid::Length(seg.len).into());
        }
        vq.add(hal, &[], &[seg], token)
    }
    /// The event the device wrote at `offset` (after its used entry came
    /// back; the caller re-posts the buffer).
    #[inline]
    pub fn at<D: DmaBuffer>(buf: &D, offset: usize) -> Event {
        buf.sync_for_cpu(offset, EVENT_LEN);
        let mut b = [0u8; EVENT_LEN];
        buf.read_bytes(offset, &mut b);
        Event::decode(&b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scsi::wire::Response;
    use pure_hw::BusAddr;
    use pure_hw::dma::HostDma;
    use std::vec;

    #[test]
    fn request_area_and_chain_shape() {
        let lun = Lun::new(0, 0).unwrap();
        let cmd = pure_scsi::Command::read10(8, 2, false, 512);
        let req = Request::new(lun, 77, cmd.cdb.as_bytes());
        let mut buf = HostDma::new(vec![0u8; ReqBuf::LEN + 4], BusAddr(0x9000));
        let area = ReqBuf { offset: 4 };
        let (r, resp) = area.stage(&mut buf, &req).unwrap();
        assert_eq!(r, Segment::new(BusAddr(0x9004), 51));
        assert_eq!(resp, Segment::new(BusAddr(0x9004 + 51), 108));
        assert_eq!(buf.bytes()[4..12], lun.0);
        assert_eq!(buf.bytes()[4 + 19], 0x28);
        assert_eq!(
            area.response(&buf).response(),
            Response::Other(0xff),
            "poisoned"
        );
        assert!(matches!(
            ReqBuf { offset: 8 }.stage(&mut buf, &req),
            Err(Invalid::BufferTooSmall { .. })
        ));
        let long = [0u8; 33];
        assert_eq!(
            area.stage(&mut buf, &Request::new(lun, 0, &long)),
            Err(Invalid::Length(33))
        );
        // Sense extraction clamps to what the response says.
        let mut b = HostDma::new(vec![0u8; ReqBuf::LEN], BusAddr(0));
        let area = ReqBuf { offset: 0 };
        let mut hdr = CmdResp {
            sense_len: 18,
            status: pure_scsi::Status::CheckCondition.raw(),
            ..CmdResp::default()
        }
        .encode()
        .to_vec();
        hdr.extend_from_slice(&pure_scsi::fixed_sense(
            pure_scsi::SenseKey::IllegalRequest,
            pure_scsi::sense::asc::INVALID_OPCODE,
            0,
        ));
        b.write_bytes(REQ_LEN, &hdr);
        let resp = area.response(&b);
        assert_eq!(resp.status, 2);
        let mut sense = [0u8; 96];
        assert_eq!(area.sense(&b, &resp, &mut sense), 18);
        assert_eq!(pure_scsi::Sense::normalize(&sense[..18]).unwrap().asc, 0x20);
        let d = ScsiDevice {
            features: ScsiFeatures::HOTPLUG,
            num_queues: 4,
            seg_max: 126,
            max_sectors: 0xffff,
            cmd_per_lun: 128,
            event_info_size: 0,
            sense_size: 96,
            cdb_size: 32,
            max_channel: 0,
            max_target: 255,
            max_lun: 16383,
        };
        assert_eq!(d.req_queue(3), Ok(5));
        assert_eq!(d.req_queue(4), Err(Invalid::QueueIndex(6)));
        assert_eq!(d.num_virtqueues(), 6);
        assert_eq!(d.num_targets(), 256);
        assert_eq!(d.cmd_per_lun(64), 64);
        assert_eq!(d.max_segments(16), 14);
        assert_eq!(d.max_segments(256), 126);
        assert_eq!(d.max_segments(2), 1);
        assert_eq!(
            control::logical_unit_reset(lun).subtype,
            wire::TMF_LOGICAL_UNIT_RESET
        );
        assert_eq!(control::abort_task(lun, 9).tag, 9);
        assert!(ScsiFeatures::LINUX.contains(ScsiFeatures::T10_PI));
        assert!(!ScsiFeatures::SUPPORTED.contains(ScsiFeatures::T10_PI));
        assert_eq!(wanted(Kind::Modern), Features(ScsiFeatures::SUPPORTED.0));
    }
}
