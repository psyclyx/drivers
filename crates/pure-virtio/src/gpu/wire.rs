//! virtio-gpu on-the-wire structures (`include/uapi/linux/virtio_gpu.h`):
//! the control header, the 2D command bodies, the cursor command, the
//! responses, memory entries, configuration offsets. Pure codecs over
//! bytes; the device model decodes with the same code.

use pure_hw::ByteSource;

/// `VIRTIO_GPU_CMD_GET_DISPLAY_INFO`.
pub const CMD_GET_DISPLAY_INFO: u32 = 0x0100;
/// `VIRTIO_GPU_CMD_RESOURCE_CREATE_2D`.
pub const CMD_RESOURCE_CREATE_2D: u32 = 0x0101;
/// `VIRTIO_GPU_CMD_RESOURCE_UNREF`.
pub const CMD_RESOURCE_UNREF: u32 = 0x0102;
/// `VIRTIO_GPU_CMD_SET_SCANOUT`.
pub const CMD_SET_SCANOUT: u32 = 0x0103;
/// `VIRTIO_GPU_CMD_RESOURCE_FLUSH`.
pub const CMD_RESOURCE_FLUSH: u32 = 0x0104;
/// `VIRTIO_GPU_CMD_TRANSFER_TO_HOST_2D`.
pub const CMD_TRANSFER_TO_HOST_2D: u32 = 0x0105;
/// `VIRTIO_GPU_CMD_RESOURCE_ATTACH_BACKING`.
pub const CMD_RESOURCE_ATTACH_BACKING: u32 = 0x0106;
/// `VIRTIO_GPU_CMD_RESOURCE_DETACH_BACKING`.
pub const CMD_RESOURCE_DETACH_BACKING: u32 = 0x0107;
/// `VIRTIO_GPU_CMD_GET_CAPSET_INFO`.
pub const CMD_GET_CAPSET_INFO: u32 = 0x0108;
/// `VIRTIO_GPU_CMD_GET_CAPSET`.
pub const CMD_GET_CAPSET: u32 = 0x0109;
/// `VIRTIO_GPU_CMD_GET_EDID`.
pub const CMD_GET_EDID: u32 = 0x010a;
/// `VIRTIO_GPU_CMD_UPDATE_CURSOR`.
pub const CMD_UPDATE_CURSOR: u32 = 0x0300;
/// `VIRTIO_GPU_CMD_MOVE_CURSOR`.
pub const CMD_MOVE_CURSOR: u32 = 0x0301;
/// `VIRTIO_GPU_RESP_OK_NODATA`.
pub const RESP_OK_NODATA: u32 = 0x1100;
/// `VIRTIO_GPU_RESP_OK_DISPLAY_INFO`.
pub const RESP_OK_DISPLAY_INFO: u32 = 0x1101;
/// `VIRTIO_GPU_RESP_OK_CAPSET_INFO`.
pub const RESP_OK_CAPSET_INFO: u32 = 0x1102;
/// `VIRTIO_GPU_RESP_OK_CAPSET`.
pub const RESP_OK_CAPSET: u32 = 0x1103;
/// `VIRTIO_GPU_RESP_OK_EDID`.
pub const RESP_OK_EDID: u32 = 0x1104;
/// `VIRTIO_GPU_RESP_OK_RESOURCE_UUID`.
pub const RESP_OK_RESOURCE_UUID: u32 = 0x1105;
/// `VIRTIO_GPU_RESP_OK_MAP_INFO`.
pub const RESP_OK_MAP_INFO: u32 = 0x1106;
/// `VIRTIO_GPU_RESP_ERR_UNSPEC`: the first error response.
pub const RESP_ERR_UNSPEC: u32 = 0x1200;
/// `VIRTIO_GPU_RESP_ERR_OUT_OF_MEMORY`.
pub const RESP_ERR_OUT_OF_MEMORY: u32 = 0x1201;
/// `VIRTIO_GPU_RESP_ERR_INVALID_SCANOUT_ID`.
pub const RESP_ERR_INVALID_SCANOUT_ID: u32 = 0x1202;
/// `VIRTIO_GPU_RESP_ERR_INVALID_RESOURCE_ID`.
pub const RESP_ERR_INVALID_RESOURCE_ID: u32 = 0x1203;
/// `VIRTIO_GPU_RESP_ERR_INVALID_CONTEXT_ID`.
pub const RESP_ERR_INVALID_CONTEXT_ID: u32 = 0x1204;
/// `VIRTIO_GPU_RESP_ERR_INVALID_PARAMETER`.
pub const RESP_ERR_INVALID_PARAMETER: u32 = 0x1205;
/// `VIRTIO_GPU_FLAG_FENCE`: the response carries `fence_id`.
pub const FLAG_FENCE: u32 = 1 << 0;
/// `VIRTIO_GPU_FLAG_INFO_RING_IDX`.
pub const FLAG_INFO_RING_IDX: u32 = 1 << 1;
/// `VIRTIO_GPU_MAX_SCANOUTS`.
pub const MAX_SCANOUTS: u32 = 16;
/// `VIRTIO_GPU_EVENT_DISPLAY` (`events_read`).
pub const EVENT_DISPLAY: u32 = 1 << 0;
/// `sizeof(struct virtio_gpu_ctrl_hdr)`.
pub const CTRL_HDR_LEN: usize = 24;
/// `sizeof(struct virtio_gpu_rect)`.
pub const RECT_LEN: usize = 16;
/// `sizeof(struct virtio_gpu_mem_entry)`.
pub const MEM_ENTRY_LEN: usize = 16;
/// `sizeof(struct virtio_gpu_display_one)`.
pub const DISPLAY_ONE_LEN: usize = 24;
/// `sizeof(struct virtio_gpu_resp_display_info)`.
pub const RESP_DISPLAY_INFO_LEN: usize = CTRL_HDR_LEN + MAX_SCANOUTS as usize * DISPLAY_ONE_LEN;
/// `sizeof(resp_edid.edid)`.
pub const EDID_MAX: usize = 1024;
/// `sizeof(struct virtio_gpu_resp_edid)`.
pub const RESP_EDID_LEN: usize = CTRL_HDR_LEN + 8 + EDID_MAX;
/// `sizeof(struct virtio_gpu_update_cursor)`.
pub const UPDATE_CURSOR_LEN: usize = 56;
/// `sizeof(struct virtio_gpu_resource_create_2d)`.
pub const RESOURCE_CREATE_2D_LEN: usize = 40;
/// `sizeof(struct virtio_gpu_resource_unref)`.
pub const RESOURCE_UNREF_LEN: usize = 32;
/// `sizeof(struct virtio_gpu_set_scanout)`.
pub const SET_SCANOUT_LEN: usize = 48;
/// `sizeof(struct virtio_gpu_resource_flush)`.
pub const RESOURCE_FLUSH_LEN: usize = 48;
/// `sizeof(struct virtio_gpu_transfer_to_host_2d)`.
pub const TRANSFER_TO_HOST_2D_LEN: usize = 56;
/// `sizeof(struct virtio_gpu_resource_attach_backing)`.
pub const RESOURCE_ATTACH_BACKING_LEN: usize = 32;
/// `sizeof(struct virtio_gpu_resource_detach_backing)`.
pub const RESOURCE_DETACH_BACKING_LEN: usize = 32;
/// `sizeof(struct virtio_gpu_cmd_get_edid)`.
pub const GET_EDID_LEN: usize = 32;

/// `VIRTIO_GPU_FORMAT_B8G8R8A8_UNORM`.
pub const FORMAT_B8G8R8A8_UNORM: u32 = 1;
/// `VIRTIO_GPU_FORMAT_B8G8R8X8_UNORM`: what fbcon uses (`XRGB8888`).
pub const FORMAT_B8G8R8X8_UNORM: u32 = 2;
/// `VIRTIO_GPU_FORMAT_A8R8G8B8_UNORM`.
pub const FORMAT_A8R8G8B8_UNORM: u32 = 3;
/// `VIRTIO_GPU_FORMAT_X8R8G8B8_UNORM`.
pub const FORMAT_X8R8G8B8_UNORM: u32 = 4;
/// `VIRTIO_GPU_FORMAT_R8G8B8A8_UNORM`.
pub const FORMAT_R8G8B8A8_UNORM: u32 = 67;
/// `VIRTIO_GPU_FORMAT_X8B8G8R8_UNORM`.
pub const FORMAT_X8B8G8R8_UNORM: u32 = 68;
/// `VIRTIO_GPU_FORMAT_A8B8G8R8_UNORM`.
pub const FORMAT_A8B8G8R8_UNORM: u32 = 121;
/// `VIRTIO_GPU_FORMAT_R8G8B8X8_UNORM`.
pub const FORMAT_R8G8B8X8_UNORM: u32 = 134;
/// Bytes per pixel of every format above.
pub const BYTES_PER_PIXEL: u32 = 4;

/// `struct virtio_gpu_config` field offsets.
pub mod config {
    /// `events_read` (u32, ro).
    pub const EVENTS_READ: usize = 0;
    /// `events_clear` (u32, wo).
    pub const EVENTS_CLEAR: usize = 4;
    /// `num_scanouts` (u32).
    pub const NUM_SCANOUTS: usize = 8;
    /// `num_capsets` (u32).
    pub const NUM_CAPSETS: usize = 12;
    /// `blob_alignment` (u32, `VIRTIO_GPU_F_BLOB_ALIGNMENT`).
    pub const BLOB_ALIGNMENT: usize = 16;
    /// Bytes.
    pub const LEN: usize = 20;
}

/// `struct virtio_gpu_ctrl_hdr`: every command and response starts with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CtrlHdr {
    /// `VIRTIO_GPU_CMD_*` or `VIRTIO_GPU_RESP_*`.
    pub type_: u32,
    /// `VIRTIO_GPU_FLAG_*`.
    pub flags: u32,
    /// Fence id, when `FLAG_FENCE`.
    pub fence_id: u64,
    /// 3D context (0 for 2D).
    pub ctx_id: u32,
    /// Command ring index, when `FLAG_INFO_RING_IDX`.
    pub ring_idx: u8,
}

impl CtrlHdr {
    /// A header for command `type_` with no flags.
    #[must_use]
    pub const fn new(type_: u32) -> Self {
        Self {
            type_,
            flags: 0,
            fence_id: 0,
            ctx_id: 0,
            ring_idx: 0,
        }
    }
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; CTRL_HDR_LEN] {
        let mut b = [0u8; CTRL_HDR_LEN];
        b[0..4].copy_from_slice(&self.type_.to_le_bytes());
        b[4..8].copy_from_slice(&self.flags.to_le_bytes());
        b[8..16].copy_from_slice(&self.fence_id.to_le_bytes());
        b[16..20].copy_from_slice(&self.ctx_id.to_le_bytes());
        b[20] = self.ring_idx;
        b
    }
    /// Decode from 24 bytes.
    #[inline]
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            type_: b.u32_at(0),
            flags: b.u32_at(4),
            fence_id: b.u64_at(8),
            ctx_id: b.u32_at(16),
            ring_idx: b.u8_at(20),
        }
    }
    /// Is `FLAG_FENCE` set?
    #[inline]
    #[must_use]
    pub const fn fenced(&self) -> bool {
        self.flags & FLAG_FENCE != 0
    }
    /// The response type.
    #[inline]
    #[must_use]
    pub const fn response(&self) -> Response {
        Response::from_type(self.type_)
    }
}

/// `struct virtio_gpu_rect`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Rect {
    /// Left.
    pub x: u32,
    /// Top.
    pub y: u32,
    /// Width in pixels.
    pub width: u32,
    /// Height in pixels.
    pub height: u32,
}

impl Rect {
    /// A rectangle.
    #[must_use]
    pub const fn new(x: u32, y: u32, width: u32, height: u32) -> Self {
        Self {
            x,
            y,
            width,
            height,
        }
    }
    /// Encode little-endian.
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; RECT_LEN] {
        let mut b = [0u8; RECT_LEN];
        b[0..4].copy_from_slice(&self.x.to_le_bytes());
        b[4..8].copy_from_slice(&self.y.to_le_bytes());
        b[8..12].copy_from_slice(&self.width.to_le_bytes());
        b[12..16].copy_from_slice(&self.height.to_le_bytes());
        b
    }
    /// Decode from 16 bytes at `off`.
    #[inline]
    #[must_use]
    pub fn decode_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> Self {
        Self {
            x: b.u32_at(off),
            y: b.u32_at(off + 4),
            width: b.u32_at(off + 8),
            height: b.u32_at(off + 12),
        }
    }
    /// Does `self` lie inside a `width` × `height` surface, without
    /// overflowing (`virtio_gpu_plane` checks the framebuffer bounds; the
    /// device answers `ERR_INVALID_PARAMETER` otherwise)?
    #[must_use]
    pub const fn fits(&self, width: u32, height: u32) -> bool {
        match (
            self.x.checked_add(self.width),
            self.y.checked_add(self.height),
        ) {
            (Some(r), Some(b)) => r <= width && b <= height,
            _ => false,
        }
    }
}

/// `struct virtio_gpu_display_one`: one scanout's mode.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DisplayOne {
    /// Position and size.
    pub r: Rect,
    /// Non-zero when the scanout is connected and enabled.
    pub enabled: u32,
    /// Flags (none defined).
    pub flags: u32,
}

impl DisplayOne {
    /// Encode little-endian.
    #[must_use]
    pub fn encode(&self) -> [u8; DISPLAY_ONE_LEN] {
        let mut b = [0u8; DISPLAY_ONE_LEN];
        b[0..16].copy_from_slice(&self.r.encode());
        b[16..20].copy_from_slice(&self.enabled.to_le_bytes());
        b[20..24].copy_from_slice(&self.flags.to_le_bytes());
        b
    }
    /// Decode from 24 bytes at `off`.
    #[must_use]
    pub fn decode_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> Self {
        Self {
            r: Rect::decode_at(b, off),
            enabled: b.u32_at(off + 16),
            flags: b.u32_at(off + 20),
        }
    }
    /// Is the output enabled?
    #[must_use]
    pub const fn is_enabled(&self) -> bool {
        self.enabled != 0
    }
}

/// `struct virtio_gpu_resp_display_info` without its header: the 16 modes.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct DisplayInfo {
    /// `pmodes[]`.
    pub pmodes: [DisplayOne; MAX_SCANOUTS as usize],
}

impl DisplayInfo {
    /// Decode the modes that follow the header at `off` (the response
    /// buffer is `RESP_DISPLAY_INFO_LEN` bytes; `off` is where its header
    /// starts).
    #[must_use]
    pub fn decode_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> Self {
        let mut pmodes = [DisplayOne::default(); MAX_SCANOUTS as usize];
        for (i, m) in pmodes.iter_mut().enumerate() {
            *m = DisplayOne::decode_at(b, off + CTRL_HDR_LEN + i * DISPLAY_ONE_LEN);
        }
        Self { pmodes }
    }
    /// Encode (header excluded).
    #[must_use]
    pub fn encode(&self) -> [u8; RESP_DISPLAY_INFO_LEN - CTRL_HDR_LEN] {
        let mut b = [0u8; RESP_DISPLAY_INFO_LEN - CTRL_HDR_LEN];
        for (i, m) in self.pmodes.iter().enumerate() {
            b[i * DISPLAY_ONE_LEN..(i + 1) * DISPLAY_ONE_LEN].copy_from_slice(&m.encode());
        }
        b
    }
    /// Enabled scanouts, by index.
    pub fn enabled(&self) -> impl Iterator<Item = (u32, &DisplayOne)> + '_ {
        self.pmodes
            .iter()
            .enumerate()
            .filter(|(_, m)| m.is_enabled())
            .map(|(i, m)| (i as u32, m))
    }
}

/// `struct virtio_gpu_mem_entry`: one piece of a resource's backing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct MemEntry {
    /// Bus address.
    pub addr: u64,
    /// Bytes.
    pub length: u32,
}

impl MemEntry {
    /// Encode little-endian (with the padding).
    #[inline(always)]
    #[must_use]
    pub fn encode(&self) -> [u8; MEM_ENTRY_LEN] {
        let mut b = [0u8; MEM_ENTRY_LEN];
        b[0..8].copy_from_slice(&self.addr.to_le_bytes());
        b[8..12].copy_from_slice(&self.length.to_le_bytes());
        b
    }
    /// Decode from 16 bytes at `off`.
    #[inline]
    #[must_use]
    pub fn decode_at<B: ByteSource + ?Sized>(b: &B, off: usize) -> Self {
        Self {
            addr: b.u64_at(off),
            length: b.u32_at(off + 8),
        }
    }
}

/// `struct virtio_gpu_cursor_pos`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct CursorPos {
    /// The scanout the cursor is on.
    pub scanout_id: u32,
    /// X.
    pub x: u32,
    /// Y.
    pub y: u32,
}

/// `struct virtio_gpu_update_cursor`: `UPDATE_CURSOR` uses every field,
/// `MOVE_CURSOR` only `pos`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct UpdateCursor {
    /// `CMD_UPDATE_CURSOR` or `CMD_MOVE_CURSOR`.
    pub hdr: CtrlHdr,
    /// Position.
    pub pos: CursorPos,
    /// The cursor image resource (update only; 0 hides the cursor).
    pub resource_id: u32,
    /// Hot spot x (update only).
    pub hot_x: u32,
    /// Hot spot y (update only).
    pub hot_y: u32,
}

impl UpdateCursor {
    /// Encode little-endian.
    #[must_use]
    pub fn encode(&self) -> [u8; UPDATE_CURSOR_LEN] {
        let mut b = [0u8; UPDATE_CURSOR_LEN];
        b[0..24].copy_from_slice(&self.hdr.encode());
        b[24..28].copy_from_slice(&self.pos.scanout_id.to_le_bytes());
        b[28..32].copy_from_slice(&self.pos.x.to_le_bytes());
        b[32..36].copy_from_slice(&self.pos.y.to_le_bytes());
        b[40..44].copy_from_slice(&self.resource_id.to_le_bytes());
        b[44..48].copy_from_slice(&self.hot_x.to_le_bytes());
        b[48..52].copy_from_slice(&self.hot_y.to_le_bytes());
        b
    }
    /// Decode from 56 bytes.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            hdr: CtrlHdr::decode(b),
            pos: CursorPos {
                scanout_id: b.u32_at(24),
                x: b.u32_at(28),
                y: b.u32_at(32),
            },
            resource_id: b.u32_at(40),
            hot_x: b.u32_at(44),
            hot_y: b.u32_at(48),
        }
    }
}

/// A response type (`VIRTIO_GPU_RESP_*`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// `VIRTIO_GPU_RESP_OK_NODATA`.
    OkNoData,
    /// `VIRTIO_GPU_RESP_OK_DISPLAY_INFO`.
    OkDisplayInfo,
    /// `VIRTIO_GPU_RESP_OK_CAPSET_INFO`.
    OkCapsetInfo,
    /// `VIRTIO_GPU_RESP_OK_CAPSET`.
    OkCapset,
    /// `VIRTIO_GPU_RESP_OK_EDID`.
    OkEdid,
    /// `VIRTIO_GPU_RESP_OK_RESOURCE_UUID`.
    OkResourceUuid,
    /// `VIRTIO_GPU_RESP_OK_MAP_INFO`.
    OkMapInfo,
    /// `VIRTIO_GPU_RESP_ERR_UNSPEC`.
    ErrUnspec,
    /// `VIRTIO_GPU_RESP_ERR_OUT_OF_MEMORY`.
    ErrOutOfMemory,
    /// `VIRTIO_GPU_RESP_ERR_INVALID_SCANOUT_ID`.
    ErrInvalidScanoutId,
    /// `VIRTIO_GPU_RESP_ERR_INVALID_RESOURCE_ID`.
    ErrInvalidResourceId,
    /// `VIRTIO_GPU_RESP_ERR_INVALID_CONTEXT_ID`.
    ErrInvalidContextId,
    /// `VIRTIO_GPU_RESP_ERR_INVALID_PARAMETER`.
    ErrInvalidParameter,
    /// Anything else (including a command type echoed back, or 0: no
    /// response written).
    Other(u32),
}

impl Response {
    /// Decode a `type` field.
    #[must_use]
    pub const fn from_type(t: u32) -> Self {
        match t {
            RESP_OK_NODATA => Self::OkNoData,
            RESP_OK_DISPLAY_INFO => Self::OkDisplayInfo,
            RESP_OK_CAPSET_INFO => Self::OkCapsetInfo,
            RESP_OK_CAPSET => Self::OkCapset,
            RESP_OK_EDID => Self::OkEdid,
            RESP_OK_RESOURCE_UUID => Self::OkResourceUuid,
            RESP_OK_MAP_INFO => Self::OkMapInfo,
            RESP_ERR_UNSPEC => Self::ErrUnspec,
            RESP_ERR_OUT_OF_MEMORY => Self::ErrOutOfMemory,
            RESP_ERR_INVALID_SCANOUT_ID => Self::ErrInvalidScanoutId,
            RESP_ERR_INVALID_RESOURCE_ID => Self::ErrInvalidResourceId,
            RESP_ERR_INVALID_CONTEXT_ID => Self::ErrInvalidContextId,
            RESP_ERR_INVALID_PARAMETER => Self::ErrInvalidParameter,
            o => Self::Other(o),
        }
    }
    /// The `type` field.
    #[must_use]
    pub const fn to_type(self) -> u32 {
        match self {
            Self::OkNoData => RESP_OK_NODATA,
            Self::OkDisplayInfo => RESP_OK_DISPLAY_INFO,
            Self::OkCapsetInfo => RESP_OK_CAPSET_INFO,
            Self::OkCapset => RESP_OK_CAPSET,
            Self::OkEdid => RESP_OK_EDID,
            Self::OkResourceUuid => RESP_OK_RESOURCE_UUID,
            Self::OkMapInfo => RESP_OK_MAP_INFO,
            Self::ErrUnspec => RESP_ERR_UNSPEC,
            Self::ErrOutOfMemory => RESP_ERR_OUT_OF_MEMORY,
            Self::ErrInvalidScanoutId => RESP_ERR_INVALID_SCANOUT_ID,
            Self::ErrInvalidResourceId => RESP_ERR_INVALID_RESOURCE_ID,
            Self::ErrInvalidContextId => RESP_ERR_INVALID_CONTEXT_ID,
            Self::ErrInvalidParameter => RESP_ERR_INVALID_PARAMETER,
            Self::Other(o) => o,
        }
    }
    /// An error response (`type >= VIRTIO_GPU_RESP_ERR_UNSPEC`, as
    /// `virtio_gpu_dequeue_ctrl_func()` tests)?
    #[must_use]
    pub const fn is_err(self) -> bool {
        self.to_type() >= RESP_ERR_UNSPEC
    }
    /// A success response (`0x1100..0x1200`)?
    #[must_use]
    pub const fn is_ok(self) -> bool {
        let t = self.to_type();
        t >= RESP_OK_NODATA && t < RESP_ERR_UNSPEC
    }
}

/// A 2D control command (`virtio_gpu_cmd_*` in `virtgpu_vq.c`): its
/// header-less body. [`encode`](Self::encode) lays it out after a
/// [`CtrlHdr`]; [`decode`](Self::decode) is what a device does with it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Command {
    /// `VIRTIO_GPU_CMD_GET_DISPLAY_INFO`: header only.
    GetDisplayInfo,
    /// `VIRTIO_GPU_CMD_RESOURCE_CREATE_2D`.
    ResourceCreate2d {
        /// Driver-chosen, non-zero.
        resource_id: u32,
        /// `VIRTIO_GPU_FORMAT_*`.
        format: u32,
        /// Pixels.
        width: u32,
        /// Pixels.
        height: u32,
    },
    /// `VIRTIO_GPU_CMD_RESOURCE_UNREF`.
    ResourceUnref {
        /// The resource.
        resource_id: u32,
    },
    /// `VIRTIO_GPU_CMD_SET_SCANOUT`: show `r` of `resource_id` on
    /// `scanout_id` (resource 0 disables the scanout).
    SetScanout {
        /// The rectangle of the resource shown.
        r: Rect,
        /// The scanout.
        scanout_id: u32,
        /// The resource.
        resource_id: u32,
    },
    /// `VIRTIO_GPU_CMD_RESOURCE_FLUSH`: the host should redraw `r`.
    ResourceFlush {
        /// The dirty rectangle.
        r: Rect,
        /// The resource.
        resource_id: u32,
    },
    /// `VIRTIO_GPU_CMD_TRANSFER_TO_HOST_2D`: copy `r` from the backing at
    /// `offset` into the host resource.
    TransferToHost2d {
        /// The rectangle.
        r: Rect,
        /// Byte offset into the backing of `r`'s first pixel.
        offset: u64,
        /// The resource.
        resource_id: u32,
    },
    /// `VIRTIO_GPU_CMD_RESOURCE_ATTACH_BACKING`: `nr_entries`
    /// [`MemEntry`]s follow the body.
    ResourceAttachBacking {
        /// The resource.
        resource_id: u32,
        /// Entries that follow.
        nr_entries: u32,
    },
    /// `VIRTIO_GPU_CMD_RESOURCE_DETACH_BACKING`.
    ResourceDetachBacking {
        /// The resource.
        resource_id: u32,
    },
    /// `VIRTIO_GPU_CMD_GET_EDID` (`VIRTIO_GPU_F_EDID`).
    GetEdid {
        /// The scanout.
        scanout: u32,
    },
}

impl Command {
    /// The longest encoding (`TRANSFER_TO_HOST_2D`).
    pub const MAX_LEN: usize = TRANSFER_TO_HOST_2D_LEN;

    /// `VIRTIO_GPU_CMD_*`.
    #[must_use]
    pub const fn type_(&self) -> u32 {
        match self {
            Self::GetDisplayInfo => CMD_GET_DISPLAY_INFO,
            Self::ResourceCreate2d { .. } => CMD_RESOURCE_CREATE_2D,
            Self::ResourceUnref { .. } => CMD_RESOURCE_UNREF,
            Self::SetScanout { .. } => CMD_SET_SCANOUT,
            Self::ResourceFlush { .. } => CMD_RESOURCE_FLUSH,
            Self::TransferToHost2d { .. } => CMD_TRANSFER_TO_HOST_2D,
            Self::ResourceAttachBacking { .. } => CMD_RESOURCE_ATTACH_BACKING,
            Self::ResourceDetachBacking { .. } => CMD_RESOURCE_DETACH_BACKING,
            Self::GetEdid { .. } => CMD_GET_EDID,
        }
    }
    /// Bytes of header plus body.
    #[must_use]
    pub const fn size(&self) -> usize {
        match self {
            Self::GetDisplayInfo => CTRL_HDR_LEN,
            Self::ResourceCreate2d { .. } => RESOURCE_CREATE_2D_LEN,
            Self::ResourceUnref { .. } => RESOURCE_UNREF_LEN,
            Self::SetScanout { .. } => SET_SCANOUT_LEN,
            Self::ResourceFlush { .. } => RESOURCE_FLUSH_LEN,
            Self::TransferToHost2d { .. } => TRANSFER_TO_HOST_2D_LEN,
            Self::ResourceAttachBacking { .. } => RESOURCE_ATTACH_BACKING_LEN,
            Self::ResourceDetachBacking { .. } => RESOURCE_DETACH_BACKING_LEN,
            Self::GetEdid { .. } => GET_EDID_LEN,
        }
    }
    /// Bytes the response needs (`vbuf->resp_size`): the header for
    /// `RESP_OK_NODATA`, more for display info and EDID.
    #[must_use]
    pub const fn response_len(&self) -> usize {
        match self {
            Self::GetDisplayInfo => RESP_DISPLAY_INFO_LEN,
            Self::GetEdid { .. } => RESP_EDID_LEN,
            _ => CTRL_HDR_LEN,
        }
    }
    /// The response type a correct device answers with.
    #[must_use]
    pub const fn expected_response(&self) -> Response {
        match self {
            Self::GetDisplayInfo => Response::OkDisplayInfo,
            Self::GetEdid { .. } => Response::OkEdid,
            _ => Response::OkNoData,
        }
    }
    /// Encode after `hdr` (whose `type_` is replaced by this command's).
    /// Returns the bytes and how many are meaningful.
    #[must_use]
    pub fn encode(&self, hdr: &CtrlHdr) -> ([u8; Self::MAX_LEN], usize) {
        let mut b = [0u8; Self::MAX_LEN];
        let h = CtrlHdr {
            type_: self.type_(),
            ..*hdr
        };
        b[..CTRL_HDR_LEN].copy_from_slice(&h.encode());
        let put32 =
            |b: &mut [u8], at: usize, v: u32| b[at..at + 4].copy_from_slice(&v.to_le_bytes());
        match *self {
            Self::GetDisplayInfo => {}
            Self::ResourceCreate2d {
                resource_id,
                format,
                width,
                height,
            } => {
                put32(&mut b, 24, resource_id);
                put32(&mut b, 28, format);
                put32(&mut b, 32, width);
                put32(&mut b, 36, height);
            }
            Self::ResourceUnref { resource_id } | Self::ResourceDetachBacking { resource_id } => {
                put32(&mut b, 24, resource_id);
            }
            Self::SetScanout {
                r,
                scanout_id,
                resource_id,
            } => {
                b[24..40].copy_from_slice(&r.encode());
                put32(&mut b, 40, scanout_id);
                put32(&mut b, 44, resource_id);
            }
            Self::ResourceFlush { r, resource_id } => {
                b[24..40].copy_from_slice(&r.encode());
                put32(&mut b, 40, resource_id);
            }
            Self::TransferToHost2d {
                r,
                offset,
                resource_id,
            } => {
                b[24..40].copy_from_slice(&r.encode());
                b[40..48].copy_from_slice(&offset.to_le_bytes());
                put32(&mut b, 48, resource_id);
            }
            Self::ResourceAttachBacking {
                resource_id,
                nr_entries,
            } => {
                put32(&mut b, 24, resource_id);
                put32(&mut b, 28, nr_entries);
            }
            Self::GetEdid { scanout } => put32(&mut b, 24, scanout),
        }
        (b, self.size())
    }
    /// Decode a command from its bytes (header included). `None` for a
    /// type this module does not know or a buffer too short for it.
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(b: &B) -> Option<(CtrlHdr, Self)> {
        if b.len() < CTRL_HDR_LEN {
            return None;
        }
        let hdr = CtrlHdr::decode(b);
        let cmd = match hdr.type_ {
            CMD_GET_DISPLAY_INFO => Self::GetDisplayInfo,
            CMD_RESOURCE_CREATE_2D => Self::ResourceCreate2d {
                resource_id: 0,
                format: 0,
                width: 0,
                height: 0,
            },
            CMD_RESOURCE_UNREF => Self::ResourceUnref { resource_id: 0 },
            CMD_SET_SCANOUT => Self::SetScanout {
                r: Rect::default(),
                scanout_id: 0,
                resource_id: 0,
            },
            CMD_RESOURCE_FLUSH => Self::ResourceFlush {
                r: Rect::default(),
                resource_id: 0,
            },
            CMD_TRANSFER_TO_HOST_2D => Self::TransferToHost2d {
                r: Rect::default(),
                offset: 0,
                resource_id: 0,
            },
            CMD_RESOURCE_ATTACH_BACKING => Self::ResourceAttachBacking {
                resource_id: 0,
                nr_entries: 0,
            },
            CMD_RESOURCE_DETACH_BACKING => Self::ResourceDetachBacking { resource_id: 0 },
            CMD_GET_EDID => Self::GetEdid { scanout: 0 },
            _ => return None,
        };
        if b.len() < cmd.size() {
            return None;
        }
        let cmd = match cmd {
            Self::GetDisplayInfo => cmd,
            Self::ResourceCreate2d { .. } => Self::ResourceCreate2d {
                resource_id: b.u32_at(24),
                format: b.u32_at(28),
                width: b.u32_at(32),
                height: b.u32_at(36),
            },
            Self::ResourceUnref { .. } => Self::ResourceUnref {
                resource_id: b.u32_at(24),
            },
            Self::ResourceDetachBacking { .. } => Self::ResourceDetachBacking {
                resource_id: b.u32_at(24),
            },
            Self::SetScanout { .. } => Self::SetScanout {
                r: Rect::decode_at(b, 24),
                scanout_id: b.u32_at(40),
                resource_id: b.u32_at(44),
            },
            Self::ResourceFlush { .. } => Self::ResourceFlush {
                r: Rect::decode_at(b, 24),
                resource_id: b.u32_at(40),
            },
            Self::TransferToHost2d { .. } => Self::TransferToHost2d {
                r: Rect::decode_at(b, 24),
                offset: b.u64_at(40),
                resource_id: b.u32_at(48),
            },
            Self::ResourceAttachBacking { .. } => Self::ResourceAttachBacking {
                resource_id: b.u32_at(24),
                nr_entries: b.u32_at(28),
            },
            Self::GetEdid { .. } => Self::GetEdid {
                scanout: b.u32_at(24),
            },
        };
        Some((hdr, cmd))
    }
}

/// The EDID response body (`struct virtio_gpu_resp_edid` after its header):
/// the valid length at `off + 24`, the bytes at `off + 32`.
#[must_use]
pub fn edid_len<B: ByteSource + ?Sized>(b: &B, off: usize) -> u32 {
    b.u32_at(off + CTRL_HDR_LEN).min(EDID_MAX as u32)
}

/// Copy the EDID bytes of a response at `off` into `out`; returns how many
/// (`virtio_get_edid_block()` reads 128-byte blocks within `size`).
pub fn edid_bytes<B: ByteSource + ?Sized>(b: &B, off: usize, out: &mut [u8]) -> usize {
    let n = (edid_len(b, off) as usize).min(out.len());
    b.read_into(off + CTRL_HDR_LEN + 8, &mut out[..n]);
    n
}

#[cfg(test)]
mod tests {
    use super::*;
    use proptest::prelude::*;

    #[test]
    fn layouts_match_the_header() {
        assert_eq!(RESP_DISPLAY_INFO_LEN, 408);
        assert_eq!(RESP_EDID_LEN, 1056);
        assert_eq!(Command::GetEdid { scanout: 1 }.size(), 32);
        let (b, n) = Command::TransferToHost2d {
            r: Rect::new(1, 2, 3, 4),
            offset: 0x1_0000_0000,
            resource_id: 7,
        }
        .encode(&CtrlHdr::new(0));
        assert_eq!(n, 56);
        assert_eq!(&b[..4], &0x0105u32.to_le_bytes());
        assert_eq!(&b[24..28], &[1, 0, 0, 0]);
        assert_eq!(&b[36..40], &[4, 0, 0, 0]);
        assert_eq!(&b[40..48], &0x1_0000_0000u64.to_le_bytes());
        assert_eq!(&b[48..52], &[7, 0, 0, 0]);
        assert_eq!(config::NUM_SCANOUTS, 8);
        assert!(Response::from_type(0x1203).is_err());
        assert!(Response::OkEdid.is_ok() && !Response::OkEdid.is_err());
        assert!(!Response::Other(0).is_ok());
        assert!(Rect::new(0, 0, 64, 64).fits(64, 64));
        assert!(!Rect::new(1, 0, 64, 64).fits(64, 64));
        assert!(!Rect::new(u32::MAX, 0, 1, 1).fits(u32::MAX, 1));
        let c = UpdateCursor {
            hdr: CtrlHdr::new(CMD_UPDATE_CURSOR),
            pos: CursorPos {
                scanout_id: 0,
                x: 10,
                y: 20,
            },
            resource_id: 3,
            hot_x: 1,
            hot_y: 2,
        };
        let b = c.encode();
        assert_eq!(&b[28..32], &[10, 0, 0, 0]);
        assert_eq!(&b[40..44], &[3, 0, 0, 0]);
        assert_eq!(UpdateCursor::decode(&b), c);
        let d = DisplayInfo::decode_at(&[0u8; RESP_DISPLAY_INFO_LEN], 0);
        assert_eq!(d.enabled().count(), 0);
        let mut resp = [0u8; RESP_EDID_LEN];
        resp[24..28].copy_from_slice(&130u32.to_le_bytes());
        resp[32] = 0x00;
        resp[33] = 0xff;
        let mut out = [0u8; 256];
        assert_eq!(edid_bytes(&resp, 0, &mut out), 130);
        assert_eq!(out[1], 0xff);
        assert_eq!(Command::decode(&[0u8; 8]), None);
        assert_eq!(Command::decode(&CtrlHdr::new(0x200).encode()), None);
    }

    fn arb_rect() -> impl Strategy<Value = Rect> {
        (any::<u32>(), any::<u32>(), any::<u32>(), any::<u32>())
            .prop_map(|(x, y, width, height)| Rect::new(x, y, width, height))
    }

    fn arb_command() -> impl Strategy<Value = Command> {
        prop_oneof![
            Just(Command::GetDisplayInfo),
            (any::<u32>(), any::<u32>(), any::<u32>(), any::<u32>()).prop_map(
                |(resource_id, format, width, height)| Command::ResourceCreate2d {
                    resource_id,
                    format,
                    width,
                    height
                }
            ),
            any::<u32>().prop_map(|resource_id| Command::ResourceUnref { resource_id }),
            (arb_rect(), any::<u32>(), any::<u32>()).prop_map(|(r, scanout_id, resource_id)| {
                Command::SetScanout {
                    r,
                    scanout_id,
                    resource_id,
                }
            }),
            (arb_rect(), any::<u32>())
                .prop_map(|(r, resource_id)| Command::ResourceFlush { r, resource_id }),
            (arb_rect(), any::<u64>(), any::<u32>()).prop_map(|(r, offset, resource_id)| {
                Command::TransferToHost2d {
                    r,
                    offset,
                    resource_id,
                }
            }),
            (any::<u32>(), any::<u32>()).prop_map(|(resource_id, nr_entries)| {
                Command::ResourceAttachBacking {
                    resource_id,
                    nr_entries,
                }
            }),
            any::<u32>().prop_map(|resource_id| Command::ResourceDetachBacking { resource_id }),
            any::<u32>().prop_map(|scanout| Command::GetEdid { scanout }),
        ]
    }

    proptest! {
        #![proptest_config(ProptestConfig { cases: if cfg!(miri) { 8 } else { 256 }, failure_persistence: None, ..ProptestConfig::default() })]

        #[test]
        fn codecs_roundtrip(t: u32, fl: u32, fence: u64, ctx: u32, ring: u8, addr: u64, len: u32, cmd in arb_command(), rt: u32) {
            let h = CtrlHdr { type_: t, flags: fl, fence_id: fence, ctx_id: ctx, ring_idx: ring };
            prop_assert_eq!(CtrlHdr::decode(&h.encode()), h);
            prop_assert_eq!(h.fenced(), fl & 1 != 0);
            let e = MemEntry { addr, length: len };
            prop_assert_eq!(MemEntry::decode_at(&e.encode(), 0), e);
            let (b, n) = cmd.encode(&h);
            let (dh, dc) = Command::decode(&b[..n]).unwrap();
            prop_assert_eq!(dc, cmd);
            prop_assert_eq!(dh.type_, cmd.type_());
            prop_assert_eq!(dh.fence_id, fence);
            prop_assert_eq!(Response::from_type(rt).to_type(), rt);
            let d = DisplayOne { r: Rect::new(t, fl, ctx, len), enabled: rt, flags: ring as u32 };
            prop_assert_eq!(DisplayOne::decode_at(&d.encode(), 0), d);
        }
    }
}
