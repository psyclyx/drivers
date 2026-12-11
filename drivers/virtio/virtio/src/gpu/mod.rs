//! virtio-gpu (VIRTIO 1.2 §5.7; Linux `drivers/gpu/drm/virtio/`): the 2D
//! command set over the control queue, the cursor queue, fences, and the
//! configuration space (`virtgpu_kms.c` `virtio_gpu_init()`,
//! `virtgpu_vq.c` `virtio_gpu_cmd_*`, `virtio_gpu_queue_fenced_ctrl_buffer()`,
//! `virtio_gpu_dequeue_ctrl_func()`, `virtgpu_fence.c`).
//!
//! | Module | Contents |
//! |--------|----------|
//! | [`wire`] | `virtio_gpu_ctrl_hdr`, the 2D command bodies, `virtio_gpu_update_cursor`, responses, config offsets |
//! | here | [`GpuDevice`] (identify, events), [`Fences`], the command channel ([`CmdBuf`], [`submit`], [`exec`]), the cursor queue, [`FORMATS`] (`fb::Format` ↔ `VIRTIO_GPU_FORMAT_*`), [`damage`], [`CmdBuf::edid_block`] |
//!
//! A control command is `[ctrl_hdr + body][data]` out-segments and one
//! `[response]` in-segment (`virtio_gpu_queue_fenced_ctrl_buffer()`:
//! `vcmd`, optional `vout`, `vresp`); the caller owns one [`CmdBuf`] area
//! per command in flight. The device answers every control command with at
//! least a header; a cursor command gets no response. 3D (virgl, blob
//! resources, capsets, contexts) is not implemented.

pub mod wire;

use fb::edid::EdidError;
use fb::{Edid, Format, Geometry};
use hw::{Barrier, Diag, DmaBuffer, Segment, Sleep, flags};

use crate::ctrl::{Controller, Timeouts};
use crate::error::{Error, Fault, Invalid, Result, Wait};
use crate::features::Features;
use crate::gpu::wire::{
    CTRL_HDR_LEN, Command, CtrlHdr, DisplayInfo, EVENT_DISPLAY, FLAG_FENCE, MAX_SCANOUTS,
    MEM_ENTRY_LEN, MemEntry, RESP_EDID_LEN, UPDATE_CURSOR_LEN, UpdateCursor, config,
};
use crate::pci::{Kind, Transport};
use crate::ring::{AddError, Slot, Virtqueue, exec_on};

flags! {
    /// `VIRTIO_GPU_F_*` as a set.
    pub struct GpuFeatures(u64) {
        /// 3D commands (virgl).
        VIRGL = 0, "VIRTIO_GPU_F_VIRGL";
        /// `GET_EDID`.
        EDID = 1, "VIRTIO_GPU_F_EDID";
        /// `RESOURCE_ASSIGN_UUID`.
        RESOURCE_UUID = 2, "VIRTIO_GPU_F_RESOURCE_UUID";
        /// Blob resources.
        RESOURCE_BLOB = 3, "VIRTIO_GPU_F_RESOURCE_BLOB";
        /// `CTX_CREATE` with `context_init`.
        CONTEXT_INIT = 4, "VIRTIO_GPU_F_CONTEXT_INIT";
        /// `blob_alignment` is valid.
        BLOB_ALIGNMENT = 5, "VIRTIO_GPU_F_BLOB_ALIGNMENT";
    }
}

impl From<GpuFeatures> for Features {
    fn from(f: GpuFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for GpuFeatures {
    fn from(f: Features) -> Self {
        GpuFeatures(f.device().0)
    }
}

impl GpuFeatures {
    /// `features[]` of `virtgpu_drv.c`.
    pub const LINUX: Self = Self(
        Self::VIRGL.0
            | Self::EDID.0
            | Self::RESOURCE_UUID.0
            | Self::RESOURCE_BLOB.0
            | Self::CONTEXT_INIT.0
            | Self::BLOB_ALIGNMENT.0,
    );
    /// What this crate implements: the 2D set, `EDID`.
    pub const SUPPORTED: Self = Self(Self::EDID.0);
}

/// The features to ask for.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    GpuFeatures::SUPPORTED.into()
}

/// The control queue (`vgdev->ctrlq`, `"control"`).
pub const CTRL_QUEUE: u16 = 0;
/// The cursor queue (`vgdev->cursorq`, `"cursor"`).
pub const CURSOR_QUEUE: u16 = 1;
/// Virtqueues a virtio-gpu has (`virtio_gpu_find_vqs()`).
pub const NUM_QUEUES: u16 = 2;

/// `virtio_gpu_translate_format()`'s table, both ways: the
/// `VIRTIO_GPU_FORMAT_*` whose memory layout is the DRM format's on a
/// little-endian host. Linux's plane offers the first four
/// (`virtio_gpu_formats[]`); the other four are the same byte orders the
/// spec names, for a device that offers them.
pub const FORMATS: [(Format, u32); 8] = [
    (Format::Xrgb8888, wire::FORMAT_B8G8R8X8_UNORM),
    (Format::Argb8888, wire::FORMAT_B8G8R8A8_UNORM),
    (Format::Bgrx8888, wire::FORMAT_X8R8G8B8_UNORM),
    (Format::Bgra8888, wire::FORMAT_A8R8G8B8_UNORM),
    (Format::Xbgr8888, wire::FORMAT_R8G8B8X8_UNORM),
    (Format::Abgr8888, wire::FORMAT_R8G8B8A8_UNORM),
    (Format::Rgbx8888, wire::FORMAT_X8B8G8R8_UNORM),
    (Format::Rgba8888, wire::FORMAT_A8B8G8R8_UNORM),
];

/// `virtio_gpu_translate_format()`: the `VIRTIO_GPU_FORMAT_*` for
/// `format` (`RESOURCE_CREATE_2D`), or `None` if virtio-gpu has none.
#[must_use]
pub const fn virtio_format(format: Format) -> Option<u32> {
    let mut i = 0;
    while i < FORMATS.len() {
        if FORMATS[i].0 as u8 == format as u8 {
            return Some(FORMATS[i].1);
        }
        i += 1;
    }
    None
}

/// The DRM format a `VIRTIO_GPU_FORMAT_*` stores, or `None` for a value
/// outside the table.
#[must_use]
pub const fn fb_format(virtio: u32) -> Option<Format> {
    let mut i = 0;
    while i < FORMATS.len() {
        if FORMATS[i].1 == virtio {
            return Some(FORMATS[i].0);
        }
        i += 1;
    }
    None
}

/// `virtio_gpu_primary_plane_update()` for a dumb framebuffer: merge the
/// damage `clips` within the scanout (`drm_atomic_helper_damage_merged()`)
/// and return the `TRANSFER_TO_HOST_2D` of that rectangle from a backing
/// laid out as `geom` (`virtio_gpu_update_dumb_bo()`: offset `y * pitch +
/// x * cpp`) followed by its `RESOURCE_FLUSH`; `None` when nothing visible
/// is damaged.
#[must_use]
pub fn damage(geom: &Geometry, clips: &[fb::Rect], resource_id: u32) -> Option<[Command; 2]> {
    let d = fb::rect::merge_damage(clips, &geom.bounds())?;
    // merge_damage clips to the bounds, so the corner is non-negative.
    let (x, y) = (d.x1.unsigned_abs(), d.y1.unsigned_abs());
    let r = wire::Rect::new(x, y, d.width(), d.height());
    Some([
        Command::TransferToHost2d {
            r,
            offset: geom.offset(x, y) as u64,
            resource_id,
        },
        Command::ResourceFlush { r, resource_id },
    ])
}

/// The pure state of a virtio-gpu after `virtio_gpu_init()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GpuDevice {
    features: GpuFeatures,
    num_scanouts: u32,
    num_capsets: u32,
    blob_alignment: u32,
}

impl GpuDevice {
    /// `virtio_gpu_init()`'s configuration reads: `num_scanouts` clamped to
    /// `VIRTIO_GPU_MAX_SCANOUTS`, `num_capsets`, `blob_alignment` when
    /// offered. `ctrl` has passed `features_ok`.
    pub fn identify<X: Transport>(ctrl: &Controller<X>) -> Result<Self> {
        let f = GpuFeatures::from(ctrl.features());
        let (num_scanouts, num_capsets) = ctrl.read_config(|x| {
            (
                x.config_read32(config::NUM_SCANOUTS),
                x.config_read32(config::NUM_CAPSETS),
            )
        })?;
        let blob_alignment = if f.contains(GpuFeatures::BLOB_ALIGNMENT) {
            ctrl.read_config(|x| x.config_read32(config::BLOB_ALIGNMENT))?
        } else {
            0
        };
        Ok(Self {
            features: f,
            num_scanouts: num_scanouts.min(MAX_SCANOUTS),
            num_capsets,
            blob_alignment,
        })
    }
    /// The negotiated device-type features.
    #[must_use]
    pub const fn features(&self) -> GpuFeatures {
        self.features
    }
    /// `vgdev->num_scanouts` (0: no KMS).
    #[must_use]
    pub const fn num_scanouts(&self) -> u32 {
        self.num_scanouts
    }
    /// `num_capsets` (3D capability sets; none are fetched here).
    #[must_use]
    pub const fn num_capsets(&self) -> u32 {
        self.num_capsets
    }
    /// `vgdev->has_edid`: `GET_EDID` may be issued.
    #[must_use]
    pub const fn has_edid(&self) -> bool {
        self.features.contains(GpuFeatures::EDID) && self.num_scanouts != 0
    }
    /// `blob_alignment` (0 without the feature).
    #[must_use]
    pub const fn blob_alignment(&self) -> u32 {
        self.blob_alignment
    }
    /// Is `scanout` one of this device's?
    pub const fn check_scanout(&self, scanout: u32) -> Result<(), Invalid> {
        if scanout < self.num_scanouts {
            Ok(())
        } else {
            Err(Invalid::Scanout(scanout))
        }
    }
    /// `virtio_gpu_config_changed_work_func()`: read `events_read`, clear
    /// what was read, and say whether `VIRTIO_GPU_EVENT_DISPLAY` was among
    /// it (the caller then re-issues `GET_DISPLAY_INFO` and `GET_EDID`).
    pub fn config_changed<X: Transport>(&self, ctrl: &Controller<X>) -> Result<bool> {
        let events = ctrl.read_config(|x| x.config_read32(config::EVENTS_READ))?;
        let display = events & EVENT_DISPLAY != 0;
        if display {
            ctrl.transport()
                .config_write32(config::EVENTS_CLEAR, EVENT_DISPLAY);
        }
        Ok(display)
    }
}

/// The fence counter (`struct virtio_gpu_fence_driver`): `emit` numbers a
/// command (`virtio_gpu_fence_emit()`), `process` records what the device
/// has reached (`virtio_gpu_fence_event_process()`: a response with
/// `fence_id` signals every fence up to it).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Fences {
    current: u64,
    last_signalled: u64,
}

impl Fences {
    /// No fences emitted.
    #[must_use]
    pub const fn new() -> Self {
        Self {
            current: 0,
            last_signalled: 0,
        }
    }
    /// `virtio_gpu_fence_emit()`: set `FLAG_FENCE` and the next id on `hdr`;
    /// returns the id.
    pub fn emit(&mut self, hdr: &mut CtrlHdr) -> u64 {
        self.current = self.current.wrapping_add(1);
        hdr.flags |= FLAG_FENCE;
        hdr.fence_id = self.current;
        self.current
    }
    /// `virtio_gpu_fence_event_process()`: a response arrived; if fenced,
    /// its id and everything before it is signalled.
    pub fn process(&mut self, resp: &CtrlHdr) {
        if resp.fenced() && resp.fence_id > self.last_signalled {
            self.last_signalled = resp.fence_id;
        }
    }
    /// Has `fence_id` been signalled?
    #[must_use]
    pub const fn signalled(&self, fence_id: u64) -> bool {
        fence_id <= self.last_signalled
    }
    /// The last id emitted.
    #[must_use]
    pub const fn current(&self) -> u64 {
        self.current
    }
    /// The last id signalled.
    #[must_use]
    pub const fn last_signalled(&self) -> u64 {
        self.last_signalled
    }
}

/// `virtio_gpu_object_shmem_init()`: the backing of a resource as
/// `virtio_gpu_mem_entry`s, one per segment, into `out`. Returns the bytes
/// written.
pub fn encode_mem_entries(segs: &[Segment], out: &mut [u8]) -> Result<usize, Invalid> {
    if segs.is_empty() {
        return Err(Invalid::EmptyChain);
    }
    let need = segs.len() * MEM_ENTRY_LEN;
    if out.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    for (i, s) in segs.iter().enumerate() {
        if s.is_empty() {
            return Err(Invalid::EmptyChain);
        }
        let e = MemEntry {
            addr: s.addr.0,
            length: s.len,
        };
        out[i * MEM_ENTRY_LEN..(i + 1) * MEM_ENTRY_LEN].copy_from_slice(&e.encode());
    }
    Ok(need)
}

/// The caller's per-command area: the command bytes then the response
/// bytes, in one buffer (`struct virtio_gpu_vbuffer`'s `buf` and
/// `resp_buf`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CmdBuf {
    /// Offset of the command within the buffer.
    pub offset: usize,
}

impl CmdBuf {
    /// Bytes one area needs for any command and its response.
    pub const LEN: usize = Command::MAX_LEN + RESP_EDID_LEN;
    /// Offset of the response within the buffer.
    #[must_use]
    pub const fn response_offset(&self) -> usize {
        self.offset + Command::MAX_LEN
    }
    /// Write `cmd` under `hdr`, zero the response area (so a response type
    /// of 0 means "not answered"), sync, and return the command and
    /// response segments.
    pub fn stage<D: DmaBuffer>(
        &self,
        buf: &mut D,
        hdr: &CtrlHdr,
        cmd: &Command,
    ) -> Result<(Segment, Segment), Invalid> {
        if buf.len() < self.offset + Self::LEN {
            return Err(Invalid::BufferTooSmall {
                need: self.offset + Self::LEN,
                have: buf.len(),
            });
        }
        let (bytes, n) = cmd.encode(hdr);
        buf.write_bytes(self.offset, &bytes[..n]);
        let resp_len = cmd.response_len();
        buf.zero(self.response_offset(), resp_len);
        buf.sync_for_device(self.offset, Self::LEN);
        Ok((
            Segment::new(buf.bus_addr_at(self.offset), n as u32),
            Segment::new(buf.bus_addr_at(self.response_offset()), resp_len as u32),
        ))
    }
    /// The response header the device wrote.
    pub fn response<D: DmaBuffer>(&self, buf: &D) -> CtrlHdr {
        buf.sync_for_cpu(self.response_offset(), CTRL_HDR_LEN);
        let mut b = [0u8; CTRL_HDR_LEN];
        buf.read_bytes(self.response_offset(), &mut b);
        CtrlHdr::decode(&b)
    }
    /// The display info of a `GET_DISPLAY_INFO` response.
    pub fn display_info<D: DmaBuffer>(&self, buf: &D) -> DisplayInfo {
        buf.sync_for_cpu(self.response_offset(), wire::RESP_DISPLAY_INFO_LEN);
        DisplayInfo::decode_at(&hw::DmaBytes(buf), self.response_offset())
    }
    /// The EDID bytes of a `GET_EDID` response, into `out`; returns how
    /// many.
    pub fn edid<D: DmaBuffer>(&self, buf: &D, out: &mut [u8]) -> usize {
        buf.sync_for_cpu(self.response_offset(), RESP_EDID_LEN);
        wire::edid_bytes(&hw::DmaBytes(buf), self.response_offset(), out)
    }
    /// The EDID of a `GET_EDID` response, copied into `out` and checked as
    /// an EDID base block (`virtio_get_edid_block()`, then
    /// `drm_edid_block_valid()`): read modes and names through
    /// [`fb::Edid`].
    pub fn edid_block<'o, D: DmaBuffer>(
        &self,
        buf: &D,
        out: &'o mut [u8; wire::EDID_MAX],
    ) -> Result<Edid<&'o [u8]>, EdidError> {
        let n = self.edid(buf, out);
        Edid::new(&out[..n])
    }
}

/// One control command and what goes with it (`struct virtio_gpu_vbuffer`:
/// `buf`, `data_buf`, `resp_buf`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer<'a> {
    /// The header (flags, fence id, context); `type_` comes from `cmd`.
    pub hdr: CtrlHdr,
    /// The command.
    pub cmd: Command,
    /// The memory entries of `RESOURCE_ATTACH_BACKING` (see
    /// [`encode_mem_entries`]); empty for every other command.
    pub data: &'a [Segment],
}

impl<'a> Transfer<'a> {
    /// A command with no fence and no data.
    #[must_use]
    pub const fn new(cmd: Command) -> Self {
        Self {
            hdr: CtrlHdr::new(0),
            cmd,
            data: &[],
        }
    }
    /// With `data` out-segments after the command.
    #[must_use]
    pub const fn with_data(cmd: Command, data: &'a [Segment]) -> Self {
        Self {
            hdr: CtrlHdr::new(0),
            cmd,
            data,
        }
    }
    /// Fenced: `fences.emit()` on the header
    /// (`virtio_gpu_queue_fenced_ctrl_buffer()` with a fence).
    #[must_use]
    pub fn fenced(mut self, fences: &mut Fences) -> Self {
        fences.emit(&mut self.hdr);
        self
    }
}

/// Queue one control command without kicking
/// (`virtio_gpu_queue_fenced_ctrl_buffer()`): stage it in `area`, add the
/// chain `[cmd][data...]` out, `[resp]` in. `scratch` must hold
/// `xfer.data.len() + 1` segments. The caller kicks when its batch is done
/// (`virtio_gpu_notify()`).
#[inline]
pub fn submit<B: Barrier + ?Sized, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &B,
    area: &CmdBuf,
    buf: &mut D,
    xfer: &Transfer<'_>,
    token: T,
    scratch: &mut [Segment],
) -> Result<Slot, AddError> {
    let (c, resp) = area.stage(buf, &xfer.hdr, &xfer.cmd)?;
    let n = xfer.data.len() + 1;
    if n > scratch.len() {
        return Err(Invalid::TooManySegments {
            have: xfer.data.len() as u32,
            max: (scratch.len() - 1) as u32,
        }
        .into());
    }
    scratch[0] = c;
    scratch[1..n].copy_from_slice(xfer.data);
    vq.add(hal, &scratch[..n], &[resp], token)
}

/// Issue one control command and wait for its response (what
/// `virtio_gpu_init()` does for `GET_DISPLAY_INFO`: queue, notify, wait on
/// `resp_wq` for `5 * HZ`): submit, kick, poll the queue for the used entry
/// with `token` (bounded by `Timeouts::gpu_response`), decode the response
/// header. A response other than the one the command expects is
/// [`Fault::Gpu`]. The queue must carry nothing else; `data` may have up to
/// 15 segments.
pub async fn exec<
    H: Sleep + Barrier + Diag + ?Sized,
    D: DmaBuffer,
    T: Copy + PartialEq,
    Q: Virtqueue<T>,
>(
    hal: &H,
    vq: &mut Q,
    area: &CmdBuf,
    buf: &mut D,
    xfer: &Transfer<'_>,
    token: T,
    timeouts: &Timeouts,
) -> Result<CtrlHdr> {
    let cmd = &xfer.cmd;
    {
        // Scoped so the scratch is not part of the future.
        let mut scratch = [Segment::default(); 16];
        submit(vq, hal, area, buf, xfer, token, &mut scratch)?;
    }
    exec_on(hal, vq, token, Wait::GpuResponse, timeouts.gpu_response).await?;
    let resp = area.response(buf);
    if resp.response() == cmd.expected_response() {
        Ok(resp)
    } else {
        Err(Fault::Gpu {
            command: cmd.type_(),
            response: resp.response(),
        }
        .into())
    }
}

/// Which response type `resp` is, as the dequeue loop classifies it
/// (`virtio_gpu_dequeue_ctrl_func()`): `Ok(())` for a success, the error
/// otherwise.
pub const fn check_response(command: &Command, resp: &CtrlHdr) -> Result<()> {
    if resp.response().is_err() {
        Err(Error::Device(Fault::Gpu {
            command: command.type_(),
            response: resp.response(),
        }))
    } else {
        Ok(())
    }
}

/// The cursor queue (`virtio_gpu_queue_cursor()`, `virtio_gpu_cursor_ping()`):
/// one out-buffer per command, no response.
pub mod cursor {
    use super::{
        AddError, Barrier, DmaBuffer, Invalid, Segment, Slot, UPDATE_CURSOR_LEN, UpdateCursor,
        Virtqueue,
    };
    use crate::gpu::wire::{CMD_MOVE_CURSOR, CMD_UPDATE_CURSOR, CtrlHdr, CursorPos};

    /// `VIRTIO_GPU_CMD_UPDATE_CURSOR`: show `resource_id` (0: hide) at `pos`
    /// with hot spot `(hot_x, hot_y)`.
    #[must_use]
    pub const fn update(pos: CursorPos, resource_id: u32, hot_x: u32, hot_y: u32) -> UpdateCursor {
        UpdateCursor {
            hdr: CtrlHdr::new(CMD_UPDATE_CURSOR),
            pos,
            resource_id,
            hot_x,
            hot_y,
        }
    }
    /// `VIRTIO_GPU_CMD_MOVE_CURSOR`: move to `pos`.
    #[must_use]
    pub const fn move_to(pos: CursorPos) -> UpdateCursor {
        UpdateCursor {
            hdr: CtrlHdr::new(CMD_MOVE_CURSOR),
            pos,
            resource_id: 0,
            hot_x: 0,
            hot_y: 0,
        }
    }
    /// Write `cmd` at `offset` into `buf`, sync, and add it as one
    /// out-buffer (`virtio_gpu_queue_cursor()` without the notify; the
    /// caller kicks).
    #[inline]
    pub fn submit<B: Barrier + ?Sized, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
        vq: &mut Q,
        hal: &B,
        buf: &mut D,
        offset: usize,
        cmd: &UpdateCursor,
        token: T,
    ) -> Result<Slot, AddError> {
        if buf.len() < offset + UPDATE_CURSOR_LEN {
            return Err(Invalid::BufferTooSmall {
                need: offset + UPDATE_CURSOR_LEN,
                have: buf.len(),
            }
            .into());
        }
        buf.write_bytes(offset, &cmd.encode());
        buf.sync_for_device(offset, UPDATE_CURSOR_LEN);
        let seg = Segment::new(buf.bus_addr_at(offset), UPDATE_CURSOR_LEN as u32);
        vq.add(hal, &[seg], &[], token)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gpu::wire::Response;
    use hw::BusAddr;
    use hw::dma::HostDma;
    use std::vec;

    #[test]
    fn fences_follow_virtgpu_fence() {
        let mut f = Fences::new();
        let mut h = CtrlHdr::new(wire::CMD_RESOURCE_FLUSH);
        assert_eq!(f.emit(&mut h), 1);
        assert!(h.fenced() && h.fence_id == 1);
        let mut h2 = CtrlHdr::new(wire::CMD_RESOURCE_FLUSH);
        assert_eq!(f.emit(&mut h2), 2);
        assert!(!f.signalled(1));
        // An unfenced response signals nothing.
        f.process(&CtrlHdr::new(wire::RESP_OK_NODATA));
        assert!(!f.signalled(1));
        // The second response signals both (everything up to it).
        f.process(&CtrlHdr {
            type_: wire::RESP_OK_NODATA,
            flags: FLAG_FENCE,
            fence_id: 2,
            ..CtrlHdr::default()
        });
        assert!(f.signalled(1) && f.signalled(2) && !f.signalled(3));
        // Out-of-order lower id does not move it back.
        f.process(&CtrlHdr {
            type_: wire::RESP_OK_NODATA,
            flags: FLAG_FENCE,
            fence_id: 1,
            ..CtrlHdr::default()
        });
        assert_eq!((f.current(), f.last_signalled()), (2, 2));
    }

    #[test]
    fn mem_entries_and_staging() {
        let segs = [
            Segment::new(BusAddr(0x1000), 4096),
            Segment::new(BusAddr(0x3000), 8192),
        ];
        let mut out = [0u8; 48];
        assert_eq!(encode_mem_entries(&segs, &mut out), Ok(32));
        assert_eq!(
            MemEntry::decode_at(&out, 16),
            MemEntry {
                addr: 0x3000,
                length: 8192
            }
        );
        assert_eq!(encode_mem_entries(&[], &mut out), Err(Invalid::EmptyChain));
        assert!(encode_mem_entries(&segs, &mut out[..16]).is_err());
        assert_eq!(
            encode_mem_entries(&[Segment::new(BusAddr(1), 0)], &mut out),
            Err(Invalid::EmptyChain)
        );
        let mut buf = HostDma::new(vec![0u8; CmdBuf::LEN + 8], BusAddr(0x9000));
        let area = CmdBuf { offset: 8 };
        let cmd = Command::GetEdid { scanout: 0 };
        let (c, r) = area.stage(&mut buf, &CtrlHdr::new(0), &cmd).unwrap();
        assert_eq!(c, Segment::new(BusAddr(0x9008), 32));
        assert_eq!(
            r,
            Segment::new(
                BusAddr(0x9008 + Command::MAX_LEN as u64),
                RESP_EDID_LEN as u32
            )
        );
        assert_eq!(area.response(&buf).response(), Response::Other(0));
        assert!(matches!(
            CmdBuf { offset: 100 }.stage(&mut buf, &CtrlHdr::new(0), &cmd),
            Err(Invalid::BufferTooSmall { .. })
        ));
        assert_eq!(
            check_response(&cmd, &CtrlHdr::new(wire::RESP_ERR_INVALID_SCANOUT_ID)),
            Err(Error::Device(Fault::Gpu {
                command: wire::CMD_GET_EDID,
                response: Response::ErrInvalidScanoutId
            }))
        );
        assert_eq!(
            check_response(&cmd, &CtrlHdr::new(wire::RESP_OK_EDID)),
            Ok(())
        );
        let c = cursor::update(
            wire::CursorPos {
                scanout_id: 0,
                x: 1,
                y: 2,
            },
            5,
            0,
            0,
        );
        assert_eq!(c.hdr.type_, wire::CMD_UPDATE_CURSOR);
        assert_eq!(cursor::move_to(c.pos).hdr.type_, wire::CMD_MOVE_CURSOR);
        assert!(GpuFeatures::LINUX.contains(GpuFeatures::VIRGL));
        assert!(!GpuFeatures::SUPPORTED.contains(GpuFeatures::VIRGL));
        assert_eq!(wanted(Kind::Modern), Features(GpuFeatures::EDID.0));
    }

    #[test]
    fn formats_follow_virtio_gpu_translate_format() {
        assert_eq!(
            virtio_format(Format::Xrgb8888),
            Some(wire::FORMAT_B8G8R8X8_UNORM)
        );
        assert_eq!(
            virtio_format(Format::Bgra8888),
            Some(wire::FORMAT_A8R8G8B8_UNORM)
        );
        assert_eq!(virtio_format(Format::Rgb565), None);
        assert_eq!(
            fb_format(wire::FORMAT_R8G8B8A8_UNORM),
            Some(Format::Abgr8888)
        );
        assert_eq!(fb_format(0), None);
        for (f, v) in FORMATS {
            assert_eq!((virtio_format(f), fb_format(v)), (Some(v), Some(f)));
            assert_eq!(f.cpp(), 4);
        }
    }

    #[test]
    fn damage_is_merged_clipped_transfer_then_flush() {
        let g = Geometry::packed(64, 32, Format::Xrgb8888).unwrap();
        let clips = [fb::Rect::new(4, 2, 8, 8), fb::Rect::new(60, 30, 10, 10)];
        let [t, f] = damage(&g, &clips, 3).unwrap();
        let r = wire::Rect::new(4, 2, 60, 30);
        assert_eq!(
            t,
            Command::TransferToHost2d {
                r,
                offset: (2 * 64 * 4 + 4 * 4) as u64,
                resource_id: 3
            }
        );
        assert_eq!(f, Command::ResourceFlush { r, resource_id: 3 });
        assert!(r.fits(64, 32));
        assert_eq!(damage(&g, &[fb::Rect::new(-9, -9, 4, 4)], 3), None);
        assert_eq!(damage(&g, &[], 3), None);
    }

    #[test]
    fn edid_block_validates_through_fb() {
        let area = CmdBuf { offset: 0 };
        let mut buf = HostDma::new(vec![0u8; CmdBuf::LEN], BusAddr(0x9000));
        let mut block = [0u8; 128];
        block[..8].copy_from_slice(&fb::edid::HEADER);
        block[8] = 0x49; // "RHT": QEMU's manufacturer id
        block[9] = 0x14;
        let sum = block.iter().fold(0u8, |a, b| a.wrapping_add(*b));
        block[127] = 0u8.wrapping_sub(sum);
        let off = area.response_offset();
        buf.write_bytes(off + CTRL_HDR_LEN, &128u32.to_le_bytes());
        buf.write_bytes(off + CTRL_HDR_LEN + 8, &block);
        let mut raw = [0u8; wire::EDID_MAX];
        let e = area.edid_block(&buf, &mut raw).unwrap();
        assert_eq!(e.manufacturer(), *b"RHT");
        block[127] ^= 1;
        buf.write_bytes(off + CTRL_HDR_LEN + 8, &block);
        assert!(area.edid_block(&buf, &mut raw).is_err());
    }
}
