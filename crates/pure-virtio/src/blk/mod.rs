//! virtio-blk (VIRTIO 1.2 §5.2; Linux `drivers/block/virtio_blk.c`): the
//! feature table, the limits `virtblk_read_limits()` derives, request
//! building (`virtblk_setup_cmd()`, `virtblk_add_req()`,
//! `virtblk_setup_discard_write_zeroes_erase()`, `virtblk_get_id()`) and
//! status decoding (`virtblk_result()`).
//!
//! Multi-queue (`VIRTIO_BLK_F_MQ`) is `num_queues` independent request
//! queues; each is a [`crate::ring::Virtqueue`] the caller owns and drives
//! from whatever context it likes (Linux: one blk-mq hardware context
//! each). Requests are the same on every queue.

pub mod wire;

use pure_hw::wait::wait_for;
use pure_hw::{DmaBuffer, Hal, Segment, flags};

use crate::blk::wire::{
    DISCARD_SEGMENT_LEN, DiscardSegment, ID_BYTES, OUT_HDR_LEN, OutHdr, SECTOR_SIZE, STATUS_LEN,
    Status, T_DISCARD, T_FLUSH, T_GET_ID, T_IN, T_OUT, T_SECURE_ERASE, T_WRITE_ZEROES,
    WRITE_ZEROES_FLAG_UNMAP, config,
};
use crate::ctrl::{Controller, Timeouts};
use crate::error::{Error, Invalid, Wait};
use crate::features::Features;
use crate::pci::{Kind, Transport};
use crate::ring::{AddError, Slot, Virtqueue};

flags! {
    /// `VIRTIO_BLK_F_*` as a set.
    pub struct BlkFeatures(u64) {
        /// Legacy: barriers.
        BARRIER = 0, "VIRTIO_BLK_F_BARRIER";
        /// Maximum segment size in the configuration.
        SIZE_MAX = 1, "VIRTIO_BLK_F_SIZE_MAX";
        /// Maximum segment count in the configuration.
        SEG_MAX = 2, "VIRTIO_BLK_F_SEG_MAX";
        /// Legacy geometry in the configuration.
        GEOMETRY = 4, "VIRTIO_BLK_F_GEOMETRY";
        /// Read-only.
        RO = 5, "VIRTIO_BLK_F_RO";
        /// Block size in the configuration.
        BLK_SIZE = 6, "VIRTIO_BLK_F_BLK_SIZE";
        /// Legacy: SCSI passthrough.
        SCSI = 7, "VIRTIO_BLK_F_SCSI";
        /// Flush.
        FLUSH = 9, "VIRTIO_BLK_F_FLUSH";
        /// Topology in the configuration.
        TOPOLOGY = 10, "VIRTIO_BLK_F_TOPOLOGY";
        /// Writeback mode in the configuration.
        CONFIG_WCE = 11, "VIRTIO_BLK_F_CONFIG_WCE";
        /// More than one request queue.
        MQ = 12, "VIRTIO_BLK_F_MQ";
        /// Discard.
        DISCARD = 13, "VIRTIO_BLK_F_DISCARD";
        /// Write zeroes.
        WRITE_ZEROES = 14, "VIRTIO_BLK_F_WRITE_ZEROES";
        /// Secure erase.
        SECURE_ERASE = 16, "VIRTIO_BLK_F_SECURE_ERASE";
        /// Zoned block device.
        ZONED = 17, "VIRTIO_BLK_F_ZONED";
    }
}

impl From<BlkFeatures> for Features {
    fn from(f: BlkFeatures) -> Self {
        Features(f.0)
    }
}

impl From<Features> for BlkFeatures {
    fn from(f: Features) -> Self {
        BlkFeatures(f.device().0)
    }
}

impl BlkFeatures {
    /// `features_legacy[]` of `virtio_blk.c`, which is also `features[]`
    /// minus `ZONED`.
    pub const LINUX_LEGACY: Self = Self(
        Self::SEG_MAX.0
            | Self::SIZE_MAX.0
            | Self::GEOMETRY.0
            | Self::RO.0
            | Self::BLK_SIZE.0
            | Self::FLUSH.0
            | Self::TOPOLOGY.0
            | Self::CONFIG_WCE.0
            | Self::MQ.0
            | Self::DISCARD.0
            | Self::WRITE_ZEROES.0
            | Self::SECURE_ERASE.0,
    );
    /// `features[]`: the legacy table plus `ZONED`.
    pub const LINUX: Self = Self(Self::LINUX_LEGACY.0 | Self::ZONED.0);
    /// What this crate implements: Linux's legacy table (no zoned
    /// commands).
    pub const SUPPORTED: Self = Self::LINUX_LEGACY;
}

/// The features to ask for.
#[must_use]
pub fn wanted(_kind: Kind) -> Features {
    BlkFeatures::SUPPORTED.into()
}

/// `MAX_DISCARD_SEGMENTS`.
pub const MAX_DISCARD_SEGMENTS: u32 = 256;
/// `VIRTIO_BLK_MAX_SG_ELEMS`.
pub const MAX_SG_ELEMS: u32 = 32768;
/// Descriptors a request takes besides its data: the out header and the
/// status byte.
pub const HEADER_DESCRIPTORS: u32 = 2;

/// What `virtblk_read_limits()` and `virtblk_probe()` learn about the disk
/// (`struct queue_limits` fields it fills, plus the virtio-specific ones).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Limits {
    /// `capacity` in 512-byte sectors.
    pub capacity: u64,
    /// `max_segments`: `seg_max` clamped to `MAX_SG_ELEMS - 2` and to
    /// `ring_size - 2` (every request spends two descriptors on headers).
    pub max_segments: u32,
    /// `max_segment_size`: `size_max`, or `u32::MAX`.
    pub max_segment_size: u32,
    /// `logical_block_size`: `blk_size`, or 512.
    pub logical_block_size: u32,
    /// `physical_block_size`: `logical << physical_block_exp`.
    pub physical_block_size: u32,
    /// `alignment_offset` in bytes.
    pub alignment_offset: u32,
    /// `io_min` in bytes (0: unknown).
    pub io_min: u32,
    /// `io_opt` in bytes (0: unknown).
    pub io_opt: u32,
    /// Read-only (`VIRTIO_BLK_F_RO`).
    pub read_only: bool,
    /// Writeback cache in use (`virtblk_get_cache_mode()`).
    pub writeback: bool,
    /// `num_queues` (1 without `MQ`).
    pub num_queues: u16,
    /// `max_hw_discard_sectors` (0: no discard).
    pub max_discard_sectors: u32,
    /// `max_discard_segments` (0: no discard).
    pub max_discard_segments: u32,
    /// `discard_granularity` in bytes (0: no discard).
    pub discard_granularity: u32,
    /// `max_write_zeroes_sectors` (0: no write zeroes).
    pub max_write_zeroes_sectors: u32,
    /// `max_write_zeroes_seg`.
    pub max_write_zeroes_segments: u32,
    /// `write_zeroes_may_unmap`.
    pub write_zeroes_may_unmap: bool,
    /// `max_secure_erase_sectors` (0: none).
    pub max_secure_erase_sectors: u32,
    /// Legacy geometry, if `VIRTIO_BLK_F_GEOMETRY`: cylinders, heads,
    /// sectors.
    pub geometry: Option<(u16, u8, u8)>,
}

impl Limits {
    /// Bytes per logical block.
    #[must_use]
    pub const fn block_size(&self) -> u32 {
        self.logical_block_size
    }
    /// Capacity in logical blocks (`DIV_ROUND_UP(capacity, lbs >> 9)`).
    #[must_use]
    pub const fn blocks(&self) -> u64 {
        let per = (self.logical_block_size >> 9) as u64;
        if per == 0 {
            self.capacity
        } else {
            self.capacity.div_ceil(per)
        }
    }
    /// Does the device do discard?
    #[must_use]
    pub const fn has_discard(&self) -> bool {
        self.max_discard_segments != 0
    }
}

/// The pure state of a virtio-blk device after `virtblk_probe()`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BlkDevice {
    features: BlkFeatures,
    limits: Limits,
}

impl BlkDevice {
    /// `virtblk_read_limits()` + the probe-time reads: `ctrl` has passed
    /// `features_ok`; `min_ring_size` is the smallest ring among the request
    /// queues (it caps `max_segments`).
    pub fn probe<X: Transport>(ctrl: &Controller<X>, min_ring_size: u16) -> Result<Self, Error> {
        let f = BlkFeatures::from(ctrl.features());
        let has = |b: BlkFeatures| f.contains(b);
        // We need to know how many segments before we allocate.
        let mut sg_elems = if has(BlkFeatures::SEG_MAX) {
            ctrl.read_config(|x| x.config_read32(config::SEG_MAX))?
        } else {
            0
        };
        // We need at least one SG element, whatever they say.
        if sg_elems == 0 {
            sg_elems = 1;
        }
        // Prevent integer overflows and honor max vq size
        sg_elems = sg_elems.min(MAX_SG_ELEMS - HEADER_DESCRIPTORS);
        // Clamp max_segments to (ring_size - 2) across all virtqueues
        sg_elems = sg_elems.min(
            u32::from(min_ring_size)
                .saturating_sub(HEADER_DESCRIPTORS)
                .max(1),
        );
        let max_segment_size = if has(BlkFeatures::SIZE_MAX) {
            ctrl.read_config(|x| x.config_read32(config::SIZE_MAX))?
        } else {
            u32::MAX
        };
        let logical_block_size = if has(BlkFeatures::BLK_SIZE) {
            ctrl.read_config(|x| x.config_read32(config::BLK_SIZE))?
        } else {
            SECTOR_SIZE
        };
        let (mut physical_block_size, mut alignment_offset, mut io_min, mut io_opt) =
            (logical_block_size, 0, 0, 0);
        if has(BlkFeatures::TOPOLOGY) {
            let (exp, align, min, opt) = ctrl.read_config(|x| {
                (
                    x.config_read8(config::PHYSICAL_BLOCK_EXP),
                    x.config_read8(config::ALIGNMENT_OFFSET),
                    x.config_read16(config::MIN_IO_SIZE),
                    x.config_read32(config::OPT_IO_SIZE),
                )
            })?;
            if exp != 0 {
                physical_block_size = logical_block_size << exp;
            }
            if align != 0 {
                alignment_offset = logical_block_size * u32::from(align);
            }
            if min != 0 {
                io_min = logical_block_size * u32::from(min);
            }
            if opt != 0 {
                io_opt = logical_block_size.wrapping_mul(opt);
            }
        }
        let (mut max_discard_sectors, mut max_discard_segs, mut discard_granularity) =
            (0u32, 0u32, 0u32);
        if has(BlkFeatures::DISCARD) {
            let (align, max, seg) = ctrl.read_config(|x| {
                (
                    x.config_read32(config::DISCARD_SECTOR_ALIGNMENT),
                    x.config_read32(config::MAX_DISCARD_SECTORS),
                    x.config_read32(config::MAX_DISCARD_SEG),
                )
            })?;
            discard_granularity = align;
            max_discard_sectors = if max == 0 { u32::MAX } else { max };
            max_discard_segs = seg;
        }
        let (
            mut max_write_zeroes_sectors,
            mut max_write_zeroes_segments,
            mut write_zeroes_may_unmap,
        ) = (0u32, 0u32, false);
        if has(BlkFeatures::WRITE_ZEROES) {
            let (max, seg, unmap) = ctrl.read_config(|x| {
                (
                    x.config_read32(config::MAX_WRITE_ZEROES_SECTORS),
                    x.config_read32(config::MAX_WRITE_ZEROES_SEG),
                    x.config_read8(config::WRITE_ZEROES_MAY_UNMAP),
                )
            })?;
            max_write_zeroes_sectors = if max == 0 { u32::MAX } else { max };
            max_write_zeroes_segments = seg;
            write_zeroes_may_unmap = unmap != 0;
        }
        let mut max_secure_erase_sectors = 0;
        if has(BlkFeatures::SECURE_ERASE) {
            let (align, max, seg) = ctrl.read_config(|x| {
                (
                    x.config_read32(config::SECURE_ERASE_SECTOR_ALIGNMENT),
                    x.config_read32(config::MAX_SECURE_ERASE_SECTORS),
                    x.config_read32(config::MAX_SECURE_ERASE_SEG),
                )
            })?;
            if align == 0 || max == 0 || seg == 0 {
                return Err(Invalid::Length(0).into());
            }
            discard_granularity = if discard_granularity == 0 {
                align
            } else {
                discard_granularity.min(align)
            };
            max_secure_erase_sectors = max;
            max_discard_segs = if max_discard_segs == 0 {
                seg
            } else {
                max_discard_segs.min(seg)
            };
        }
        let mut max_discard_segments = 0;
        if has(BlkFeatures::DISCARD) || has(BlkFeatures::SECURE_ERASE) {
            if max_discard_segs == 0 {
                max_discard_segs = sg_elems;
            }
            max_discard_segments = max_discard_segs.min(MAX_DISCARD_SEGMENTS);
            discard_granularity = if discard_granularity != 0 {
                discard_granularity << wire::SECTOR_SHIFT
            } else {
                logical_block_size
            };
        }
        let capacity = ctrl.read_config(|x| x.config_read64(config::CAPACITY))?;
        let num_queues = if has(BlkFeatures::MQ) {
            ctrl.read_config(|x| x.config_read16(config::NUM_QUEUES))?
                .max(1)
        } else {
            1
        };
        // virtblk_get_cache_mode(): wce if configurable, else FLUSH.
        let writeback = if has(BlkFeatures::CONFIG_WCE) {
            ctrl.read_config(|x| x.config_read8(config::WCE))? != 0
        } else {
            has(BlkFeatures::FLUSH)
        };
        let geometry = if has(BlkFeatures::GEOMETRY) {
            Some(ctrl.read_config(|x| {
                (
                    x.config_read16(config::GEOMETRY_CYLINDERS),
                    x.config_read8(config::GEOMETRY_HEADS),
                    x.config_read8(config::GEOMETRY_SECTORS),
                )
            })?)
        } else {
            None
        };
        Ok(Self {
            features: f,
            limits: Limits {
                capacity,
                max_segments: sg_elems,
                max_segment_size,
                logical_block_size,
                physical_block_size,
                alignment_offset,
                io_min,
                io_opt,
                read_only: has(BlkFeatures::RO),
                writeback,
                num_queues,
                max_discard_sectors,
                max_discard_segments,
                discard_granularity,
                max_write_zeroes_sectors,
                max_write_zeroes_segments,
                write_zeroes_may_unmap,
                max_secure_erase_sectors,
                geometry,
            },
        })
    }

    /// The negotiated features.
    #[must_use]
    pub const fn features(&self) -> BlkFeatures {
        self.features
    }
    /// The limits.
    #[must_use]
    pub const fn limits(&self) -> &Limits {
        &self.limits
    }
    /// `virtblk_update_capacity()`: re-read `capacity` after a
    /// configuration change (the disk was resized).
    pub fn update_capacity<X: Transport>(&mut self, ctrl: &Controller<X>) -> Result<u64, Error> {
        self.limits.capacity = ctrl.read_config(|x| x.config_read64(config::CAPACITY))?;
        Ok(self.limits.capacity)
    }
    /// `virtblk_probe()`'s default tag-set depth for a queue with
    /// `ring_free` free descriptors: the ring, or half of it without
    /// indirect descriptors ("we use 2 descs per req").
    #[must_use]
    pub const fn queue_depth(ring_free: u16, indirect: bool) -> u16 {
        if indirect { ring_free } else { ring_free / 2 }
    }
    /// `init_vq()`: a ring must hold at least one segment plus the two
    /// headers.
    #[must_use]
    pub const fn min_ring_size() -> u16 {
        3
    }
}

/// One request (`virtblk_setup_cmd()`'s `type`/`sector`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Request {
    /// `VIRTIO_BLK_T_IN`: read into the data segments.
    In {
        /// Start sector (512-byte units).
        sector: u64,
    },
    /// `VIRTIO_BLK_T_OUT`: write from the data segments.
    Out {
        /// Start sector.
        sector: u64,
    },
    /// `VIRTIO_BLK_T_FLUSH`.
    Flush,
    /// `VIRTIO_BLK_T_GET_ID`: the data segment is `ID_BYTES` long.
    GetId,
    /// `VIRTIO_BLK_T_DISCARD`: the data segment holds
    /// [`DiscardSegment`]s.
    Discard,
    /// `VIRTIO_BLK_T_WRITE_ZEROES`: the data segment holds
    /// [`DiscardSegment`]s (with the unmap flag as the caller set it).
    WriteZeroes,
    /// `VIRTIO_BLK_T_SECURE_ERASE`.
    SecureErase,
}

impl Request {
    /// `VIRTIO_BLK_T_*`.
    #[must_use]
    pub const fn type_(&self) -> u32 {
        match self {
            Self::In { .. } => T_IN,
            Self::Out { .. } => T_OUT,
            Self::Flush => T_FLUSH,
            Self::GetId => T_GET_ID,
            Self::Discard => T_DISCARD,
            Self::WriteZeroes => T_WRITE_ZEROES,
            Self::SecureErase => T_SECURE_ERASE,
        }
    }
    /// The header (`out_hdr`) with `ioprio`.
    #[must_use]
    pub const fn header(&self, ioprio: u32) -> OutHdr {
        OutHdr {
            type_: self.type_(),
            ioprio,
            sector: match self {
                Self::In { sector } | Self::Out { sector } => *sector,
                _ => 0,
            },
        }
    }
    /// Does the device read the data segments (`type & VIRTIO_BLK_T_OUT`
    /// in `virtblk_add_req()`: out, discard, write zeroes, secure erase)?
    #[must_use]
    pub const fn data_is_out(&self) -> bool {
        self.type_() & T_OUT != 0
    }
    /// Does the request carry data at all?
    #[must_use]
    pub const fn has_data(&self) -> bool {
        !matches!(self, Self::Flush)
    }

    /// `virtblk_add_req()`: lay out the chain in `scratch` as
    /// `[hdr][data...]` out-segments then `[data...][status]` in-segments.
    /// Returns `(out, in)` slices of `scratch`. `data` must be empty for
    /// `Flush`, exactly one `ID_BYTES` segment for `GetId`, and non-empty
    /// otherwise.
    pub fn chain<'a>(
        &self,
        hdr: Segment,
        data: &[Segment],
        status: Segment,
        scratch: &'a mut [Segment],
    ) -> Result<(&'a [Segment], &'a [Segment]), Invalid> {
        match self {
            Self::Flush if !data.is_empty() => return Err(Invalid::Length(data.len() as u32)),
            Self::GetId if data.len() != 1 || data[0].len != ID_BYTES as u32 => {
                return Err(Invalid::Length(data.first().map_or(0, |s| s.len)));
            }
            Self::In { .. }
            | Self::Out { .. }
            | Self::Discard
            | Self::WriteZeroes
            | Self::SecureErase
                if data.is_empty() =>
            {
                return Err(Invalid::EmptyChain);
            }
            _ => {}
        }
        if hdr.len != OUT_HDR_LEN as u32 || status.len != STATUS_LEN as u32 {
            return Err(Invalid::Length(hdr.len));
        }
        let n = data.len() + 2;
        if n > scratch.len() {
            return Err(Invalid::TooManySegments {
                have: data.len() as u32,
                max: (scratch.len() - 2) as u32,
            });
        }
        scratch[0] = hdr;
        for (s, d) in scratch[1..n - 1].iter_mut().zip(data) {
            if d.is_empty() {
                return Err(Invalid::EmptyChain);
            }
            *s = *d;
        }
        scratch[n - 1] = status;
        let n_out = if self.data_is_out() { n - 1 } else { 1 };
        let (out, inp) = scratch[..n].split_at(n_out);
        Ok((out, inp))
    }
}

/// `virtblk_setup_discard_write_zeroes_erase()`: encode `ranges` as
/// `struct virtio_blk_discard_write_zeroes` entries into `out`, applying
/// `unmap` to each (`VIRTIO_BLK_WRITE_ZEROES_FLAG_UNMAP`, write zeroes
/// only). Returns the bytes written.
pub fn discard_ranges(
    ranges: &[(u64, u32)],
    unmap: bool,
    out: &mut [u8],
) -> Result<usize, Invalid> {
    let need = ranges.len() * DISCARD_SEGMENT_LEN;
    if out.len() < need {
        return Err(Invalid::BufferTooSmall {
            need,
            have: out.len(),
        });
    }
    if ranges.is_empty() {
        return Err(Invalid::EmptyChain);
    }
    for (i, (sector, num_sectors)) in ranges.iter().enumerate() {
        let seg = DiscardSegment {
            sector: *sector,
            num_sectors: *num_sectors,
            flags: if unmap { WRITE_ZEROES_FLAG_UNMAP } else { 0 },
        };
        out[i * DISCARD_SEGMENT_LEN..(i + 1) * DISCARD_SEGMENT_LEN].copy_from_slice(&seg.encode());
    }
    Ok(need)
}

/// The most segments a request chain can have given `max_segments` data
/// segments: for the scratch array a caller sizes.
#[must_use]
pub const fn chain_segments(max_segments: u32) -> usize {
    max_segments as usize + HEADER_DESCRIPTORS as usize
}

/// The caller's per-request header area: 16 bytes of `out_hdr` then the
/// status byte, in one buffer. `virtblk_req` keeps both in the request pdu.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReqBuf {
    /// Offset of the header within the buffer.
    pub offset: usize,
}

impl ReqBuf {
    /// Bytes one request's header area needs.
    pub const LEN: usize = OUT_HDR_LEN + STATUS_LEN;
    /// Write `hdr` and a poisoned status (`!0`) at `offset` into `buf`,
    /// sync, and return the header and status segments.
    pub fn stage<D: DmaBuffer>(
        &self,
        buf: &mut D,
        hdr: &OutHdr,
    ) -> Result<(Segment, Segment), Invalid> {
        if buf.len() < self.offset + Self::LEN {
            return Err(Invalid::BufferTooSmall {
                need: self.offset + Self::LEN,
                have: buf.len(),
            });
        }
        buf.write_bytes(self.offset, &hdr.encode());
        buf.write_u8(self.offset + OUT_HDR_LEN, !0);
        buf.sync_for_device(self.offset, Self::LEN);
        Ok((
            Segment::new(buf.bus_addr_at(self.offset), OUT_HDR_LEN as u32),
            Segment::new(
                buf.bus_addr_at(self.offset + OUT_HDR_LEN),
                STATUS_LEN as u32,
            ),
        ))
    }
    /// The status the device wrote.
    pub fn status<D: DmaBuffer>(&self, buf: &D) -> Status {
        buf.sync_for_cpu(self.offset + OUT_HDR_LEN, STATUS_LEN);
        Status::from_byte(buf.read_u8(self.offset + OUT_HDR_LEN))
    }
}

/// One request and its data: what `struct request` carries that
/// `virtblk_setup_cmd()` and `virtblk_map_data()` turn into descriptors.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Transfer<'a> {
    /// The request.
    pub req: Request,
    /// I/O priority (`req_get_ioprio()`); 0 for none.
    pub ioprio: u32,
    /// The data segments (empty for `Flush`).
    pub data: &'a [Segment],
}

impl<'a> Transfer<'a> {
    /// A request with `data`.
    #[must_use]
    pub const fn new(req: Request, data: &'a [Segment]) -> Self {
        Self {
            req,
            ioprio: 0,
            data,
        }
    }
}

/// Queue one request (`virtio_queue_rq()` without the kick): stage the
/// header area in `buf`, build the chain, add it. `scratch` must hold
/// `data.len() + 2` segments.
#[inline]
pub fn submit<H: Hal, D: DmaBuffer, T: Copy, Q: Virtqueue<T>>(
    vq: &mut Q,
    hal: &H,
    xfer: &Transfer<'_>,
    area: &ReqBuf,
    buf: &mut D,
    token: T,
    scratch: &mut [Segment],
) -> Result<Slot, AddError> {
    let (hdr, status) = area.stage(buf, &xfer.req.header(xfer.ioprio))?;
    let (out, inp) = xfer.req.chain(hdr, xfer.data, status, scratch)?;
    vq.add(hal, out, inp, token)
}

/// Issue `xfer` and wait for its completion (`blk_execute_rq()` as the
/// `virtblk_get_id()` path uses it): submit, kick, poll the queue for the
/// used entry with `token` (bounded by `Timeouts::request`), decode the
/// status. The queue must carry nothing else; the data may have up to 32
/// segments. Returns the used length.
pub async fn exec<H: Hal, D: DmaBuffer, T: Copy + PartialEq, Q: Virtqueue<T>>(
    hal: &H,
    vq: &mut Q,
    xfer: &Transfer<'_>,
    area: &ReqBuf,
    buf: &mut D,
    token: T,
    timeouts: &Timeouts,
) -> Result<u32, Error> {
    let mut scratch = [Segment::default(); 34];
    match submit(vq, hal, xfer, area, buf, token, &mut scratch) {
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
            Some(u) if u.token == token => Some(Ok(u.len)),
            _ => None,
        }
    })
    .await;
    let len = match r {
        Ok(Ok(len)) => len,
        Ok(Err(e)) => return Err(e),
        Err(t) => return Err(Error::timed_out(Wait::Request, t)),
    };
    match area.status(buf) {
        Status::Ok => Ok(len),
        s => Err(Error::Blk(s)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use pure_hw::BusAddr;
    use pure_hw::dma::HostDma;
    use std::vec;

    #[test]
    fn chains_follow_virtblk_add_req() {
        let hdr = Segment::new(BusAddr(0x100), 16);
        let st = Segment::new(BusAddr(0x110), 1);
        let data = [
            Segment::new(BusAddr(0x1000), 4096),
            Segment::new(BusAddr(0x2000), 512),
        ];
        let mut scratch = [Segment::default(); 8];
        let (out, inp) = Request::Out { sector: 8 }
            .chain(hdr, &data, st, &mut scratch)
            .unwrap();
        assert_eq!(out, &[hdr, data[0], data[1]]);
        assert_eq!(inp, &[st]);
        let (out, inp) = Request::In { sector: 8 }
            .chain(hdr, &data, st, &mut scratch)
            .unwrap();
        assert_eq!(out, &[hdr]);
        assert_eq!(inp, &[data[0], data[1], st]);
        let (out, inp) = Request::Flush.chain(hdr, &[], st, &mut scratch).unwrap();
        assert_eq!((out, inp), (&[hdr][..], &[st][..]));
        assert_eq!(
            Request::Flush.chain(hdr, &data, st, &mut scratch),
            Err(Invalid::Length(2))
        );
        let id = [Segment::new(BusAddr(0x3000), 20)];
        let (out, inp) = Request::GetId.chain(hdr, &id, st, &mut scratch).unwrap();
        assert_eq!((out.len(), inp.len()), (1, 2));
        assert!(Request::GetId.chain(hdr, &data, st, &mut scratch).is_err());
        assert_eq!(
            Request::In { sector: 0 }.chain(hdr, &[], st, &mut scratch),
            Err(Invalid::EmptyChain)
        );
        let mut tiny = [Segment::default(); 3];
        assert!(matches!(
            Request::Out { sector: 0 }.chain(hdr, &data, st, &mut tiny),
            Err(Invalid::TooManySegments { .. })
        ));
        assert!(Request::Discard.data_is_out() && Request::WriteZeroes.data_is_out());
        // virtblk_add_req() tests `type & VIRTIO_BLK_T_OUT`; 14 has bit 0 clear, so
        // Linux posts secure-erase ranges as an in-buffer. Kept as Linux does it.
        assert!(!Request::SecureErase.data_is_out());
        assert!(!Request::GetId.data_is_out() && !Request::Flush.has_data());
        assert_eq!(
            Request::Out { sector: 77 }.header(3),
            OutHdr {
                type_: 1,
                ioprio: 3,
                sector: 77
            }
        );
        assert_eq!(Request::Flush.header(0).sector, 0);
        assert_eq!(chain_segments(32), 34);
    }

    #[test]
    fn discard_ranges_and_request_area() {
        let mut out = [0u8; 64];
        let n = discard_ranges(&[(8, 16), (100, 1)], true, &mut out).unwrap();
        assert_eq!(n, 32);
        assert_eq!(
            DiscardSegment::decode(&out[16..32]),
            DiscardSegment {
                sector: 100,
                num_sectors: 1,
                flags: 1
            }
        );
        assert_eq!(
            discard_ranges(&[], false, &mut out),
            Err(Invalid::EmptyChain)
        );
        assert!(discard_ranges(&[(0, 1); 5], false, &mut out).is_err());
        let mut buf = HostDma::new(vec![0u8; 64], BusAddr(0x8000));
        let area = ReqBuf { offset: 17 };
        let (h, s) = area.stage(&mut buf, &Request::Flush.header(0)).unwrap();
        assert_eq!(h, Segment::new(BusAddr(0x8011), 16));
        assert_eq!(s, Segment::new(BusAddr(0x8021), 1));
        assert_eq!(buf.bytes()[17], 4);
        assert_eq!(area.status(&buf), Status::Other(0xff));
        buf.bytes_mut()[33] = 0;
        assert_eq!(area.status(&buf), Status::Ok);
        assert!(
            ReqBuf { offset: 60 }
                .stage(&mut buf, &OutHdr::default())
                .is_err()
        );
    }

    #[test]
    fn limits_helpers() {
        let l = Limits {
            capacity: 1025,
            max_segments: 1,
            max_segment_size: u32::MAX,
            logical_block_size: 4096,
            physical_block_size: 4096,
            alignment_offset: 0,
            io_min: 0,
            io_opt: 0,
            read_only: false,
            writeback: false,
            num_queues: 1,
            max_discard_sectors: 0,
            max_discard_segments: 0,
            discard_granularity: 0,
            max_write_zeroes_sectors: 0,
            max_write_zeroes_segments: 0,
            write_zeroes_may_unmap: false,
            max_secure_erase_sectors: 0,
            geometry: None,
        };
        assert_eq!(l.blocks(), 129);
        assert!(!l.has_discard());
        assert_eq!(BlkDevice::queue_depth(256, true), 256);
        assert_eq!(BlkDevice::queue_depth(256, false), 128);
        assert!(BlkFeatures::LINUX.contains(BlkFeatures::ZONED));
        assert!(!BlkFeatures::SUPPORTED.contains(BlkFeatures::ZONED));
        assert_eq!(wanted(Kind::Modern), Features(BlkFeatures::LINUX_LEGACY.0));
    }
}
