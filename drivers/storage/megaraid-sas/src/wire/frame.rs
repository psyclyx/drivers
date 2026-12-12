//! MFI message frames (`megaraid_sas.h`: `struct megasas_header`,
//! `megasas_init_frame`, `megasas_init_queue_info`, `megasas_io_frame`,
//! `megasas_pthru_frame`, `megasas_dcmd_frame`, `megasas_abort_frame`),
//! their scatter/gather entries, and the frame-count and status rules of
//! `megaraid_sas_base.c`.
//!
//! A command is one 64-byte main frame followed, if its SGL does not fit,
//! by further 64-byte frames; the host tells the firmware how many with
//! the frame address it posts. Every builder here writes little-endian
//! bytes into a caller slice and returns how many it wrote; every decoder
//! reads through [`ByteSource`].

use core::fmt;

use hw::{ByteSource, Segment};
use scsi::cdb::{Cdb, Direction, opcode};

/// `MEGAMFI_FRAME_SIZE`.
pub const MEGAMFI_FRAME_SIZE: usize = 64;

/// Bytes of frame memory per command on MFI controllers
/// (`megasas_create_frame_pool()`: `MEGAMFI_FRAME_SIZE * (15 + 1)`).
pub const MFI_FRAME_BYTES: usize = MEGAMFI_FRAME_SIZE * 16;

/// Alignment of a frame (`dma_pool_create(.., 256, ..)`): the low bits of
/// the posted address carry the frame count.
pub const FRAME_ALIGN: u64 = 256;

/// `SCSI_SENSE_BUFFERSIZE`: what `sense_len` asks for.
pub const SCSI_SENSE_BUFFERSIZE: u8 = 96;

/// Bytes per sense buffer (`dma_pool_create("megasas sense pool", .., 128, 4, 0)`).
pub const SENSE_BYTES: usize = 128;

/// Most frames a command may span (`megasas_get_frame_count()`: "if
/// (frame_count > 7) frame_count = 8").
pub const MAX_FRAME_COUNT: u8 = 8;

/// `MFI_FRAME_*` flag bits (the header's `flags`).
pub mod flags {
    /// `MFI_FRAME_POST_IN_REPLY_QUEUE`.
    pub const POST_IN_REPLY_QUEUE: u16 = 0x0000;
    /// `MFI_FRAME_DONT_POST_IN_REPLY_QUEUE`: completion only in `cmd_status`.
    pub const DONT_POST_IN_REPLY_QUEUE: u16 = 0x0001;
    /// `MFI_FRAME_SGL32`.
    pub const SGL32: u16 = 0x0000;
    /// `MFI_FRAME_SGL64`.
    pub const SGL64: u16 = 0x0002;
    /// `MFI_FRAME_SENSE32`.
    pub const SENSE32: u16 = 0x0000;
    /// `MFI_FRAME_SENSE64`.
    pub const SENSE64: u16 = 0x0004;
    /// `MFI_FRAME_DIR_NONE`.
    pub const DIR_NONE: u16 = 0x0000;
    /// `MFI_FRAME_DIR_WRITE`.
    pub const DIR_WRITE: u16 = 0x0008;
    /// `MFI_FRAME_DIR_READ`.
    pub const DIR_READ: u16 = 0x0010;
    /// `MFI_FRAME_DIR_BOTH`.
    pub const DIR_BOTH: u16 = 0x0018;
    /// `MFI_FRAME_IEEE`: the SGL is in IEEE (skinny) format.
    pub const IEEE: u16 = 0x0020;
}

/// `enum MFI_CMD_OP`.
pub mod cmd {
    /// `MFI_CMD_INIT`.
    pub const INIT: u8 = 0x0;
    /// `MFI_CMD_LD_READ`.
    pub const LD_READ: u8 = 0x1;
    /// `MFI_CMD_LD_WRITE`.
    pub const LD_WRITE: u8 = 0x2;
    /// `MFI_CMD_LD_SCSI_IO`.
    pub const LD_SCSI_IO: u8 = 0x3;
    /// `MFI_CMD_PD_SCSI_IO`.
    pub const PD_SCSI_IO: u8 = 0x4;
    /// `MFI_CMD_DCMD`.
    pub const DCMD: u8 = 0x5;
    /// `MFI_CMD_ABORT`.
    pub const ABORT: u8 = 0x6;
    /// `MFI_CMD_SMP`.
    pub const SMP: u8 = 0x7;
    /// `MFI_CMD_STP`.
    pub const STP: u8 = 0x8;
    /// `MFI_CMD_NVME`.
    pub const NVME: u8 = 0x9;
    /// `MFI_CMD_TOOLBOX`.
    pub const TOOLBOX: u8 = 0xa;
    /// `MFI_CMD_INVALID`.
    pub const INVALID: u8 = 0xff;
}

/// Byte offsets inside a frame (the `/*xxh */` comments of the structs).
pub mod off {
    /// `cmd`.
    pub const CMD: usize = 0x00;
    /// `sense_len`.
    pub const SENSE_LEN: usize = 0x01;
    /// `cmd_status`.
    pub const CMD_STATUS: usize = 0x02;
    /// `scsi_status`.
    pub const SCSI_STATUS: usize = 0x03;
    /// `target_id`.
    pub const TARGET_ID: usize = 0x04;
    /// `lun` (pass-through) / `access_byte` (LD I/O).
    pub const LUN: usize = 0x05;
    /// `cdb_len`.
    pub const CDB_LEN: usize = 0x06;
    /// `sge_count`.
    pub const SGE_COUNT: usize = 0x07;
    /// `context`.
    pub const CONTEXT: usize = 0x08;
    /// `pad_0`.
    pub const PAD_0: usize = 0x0c;
    /// `flags`.
    pub const FLAGS: usize = 0x10;
    /// `timeout` (init: `replyqueue_mask`).
    pub const TIMEOUT: usize = 0x12;
    /// `data_xfer_len` (LD I/O: `lba_count`).
    pub const DATA_XFER_LEN: usize = 0x14;
    /// `sense_buf_phys_addr_lo`; init: `queue_info_new_phys_addr_lo`;
    /// DCMD: `opcode`; abort: `abort_context`.
    pub const W18: usize = 0x18;
    /// `sense_buf_phys_addr_hi`; init: `queue_info_new_phys_addr_hi`;
    /// DCMD: `mbox`.
    pub const W1C: usize = 0x1c;
    /// LD I/O `start_lba_lo`; pass-through `cdb`; abort `abort_mfi_phys_addr_lo`.
    pub const W20: usize = 0x20;
    /// LD I/O `start_lba_hi`.
    pub const W24: usize = 0x24;
    /// The SGL of an LD I/O and of a DCMD frame.
    pub const IO_SGL: usize = 0x28;
    /// The SGL of a pass-through frame.
    pub const PTHRU_SGL: usize = 0x30;
    /// The DCMD mailbox.
    pub const DCMD_MBOX: usize = 0x1c;
}

/// `MFI_MBOX_SIZE`.
pub const MFI_MBOX_SIZE: usize = 12;

/// An MFI completion status (`enum MFI_STAT`).
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct MfiStatus(pub u8);

impl MfiStatus {
    /// `MFI_STAT_OK`.
    pub const OK: Self = Self(0x00);
    /// `MFI_STAT_INVALID_CMD`.
    pub const INVALID_CMD: Self = Self(0x01);
    /// `MFI_STAT_INVALID_DCMD`.
    pub const INVALID_DCMD: Self = Self(0x02);
    /// `MFI_STAT_INVALID_PARAMETER`.
    pub const INVALID_PARAMETER: Self = Self(0x03);
    /// `MFI_STAT_ABORT_NOT_POSSIBLE`.
    pub const ABORT_NOT_POSSIBLE: Self = Self(0x05);
    /// `MFI_STAT_DEVICE_NOT_FOUND`.
    pub const DEVICE_NOT_FOUND: Self = Self(0x0c);
    /// `MFI_STAT_LD_INIT_IN_PROGRESS`.
    pub const LD_INIT_IN_PROGRESS: Self = Self(0x18);
    /// `MFI_STAT_LD_LBA_OUT_OF_RANGE`.
    pub const LD_LBA_OUT_OF_RANGE: Self = Self(0x19);
    /// `MFI_STAT_MEMORY_NOT_AVAILABLE`.
    pub const MEMORY_NOT_AVAILABLE: Self = Self(0x20);
    /// `MFI_STAT_NOT_FOUND`.
    pub const NOT_FOUND: Self = Self(0x23);
    /// `MFI_STAT_SCSI_DONE_WITH_ERROR`.
    pub const SCSI_DONE_WITH_ERROR: Self = Self(0x2d);
    /// `MFI_STAT_SCSI_IO_FAILED`.
    pub const SCSI_IO_FAILED: Self = Self(0x2e);
    /// `MFI_STAT_SCSI_RESERVATION_CONFLICT`.
    pub const SCSI_RESERVATION_CONFLICT: Self = Self(0x2f);
    /// `MFI_STAT_LD_OFFLINE`.
    pub const LD_OFFLINE: Self = Self(0x33);
    /// `MFI_STAT_CONFIG_SEQ_MISMATCH`.
    pub const CONFIG_SEQ_MISMATCH: Self = Self(0x67);
    /// `MFI_STAT_INVALID_STATUS`: the value a polled frame carries until
    /// the firmware writes its status (`MFI_CMD_STATUS_POLL_MODE`).
    pub const INVALID_STATUS: Self = Self(0xff);

    /// `MFI_STAT_OK`?
    #[inline]
    #[must_use]
    pub const fn is_ok(self) -> bool {
        self.0 == 0
    }

    /// The Linux name, if this is one of the statuses named above.
    #[must_use]
    pub const fn name(self) -> Option<&'static str> {
        Some(match self.0 {
            0x00 => "MFI_STAT_OK",
            0x01 => "MFI_STAT_INVALID_CMD",
            0x02 => "MFI_STAT_INVALID_DCMD",
            0x03 => "MFI_STAT_INVALID_PARAMETER",
            0x05 => "MFI_STAT_ABORT_NOT_POSSIBLE",
            0x0c => "MFI_STAT_DEVICE_NOT_FOUND",
            0x18 => "MFI_STAT_LD_INIT_IN_PROGRESS",
            0x19 => "MFI_STAT_LD_LBA_OUT_OF_RANGE",
            0x20 => "MFI_STAT_MEMORY_NOT_AVAILABLE",
            0x23 => "MFI_STAT_NOT_FOUND",
            0x2d => "MFI_STAT_SCSI_DONE_WITH_ERROR",
            0x2e => "MFI_STAT_SCSI_IO_FAILED",
            0x2f => "MFI_STAT_SCSI_RESERVATION_CONFLICT",
            0x33 => "MFI_STAT_LD_OFFLINE",
            0x67 => "MFI_STAT_CONFIG_SEQ_MISMATCH",
            0xff => "MFI_STAT_INVALID_STATUS",
            _ => return None,
        })
    }
}

impl fmt::Debug for MfiStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        fmt::Display::fmt(self, f)
    }
}

impl fmt::Display for MfiStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.name() {
            Some(n) => write!(f, "{n} ({:#04x})", self.0),
            None => write!(f, "MFI status {:#04x}", self.0),
        }
    }
}

/// `struct megasas_header`, decoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Header {
    /// `cmd` (`MFI_CMD_*`).
    pub cmd: u8,
    /// `sense_len`: sense bytes the firmware wrote.
    pub sense_len: u8,
    /// `cmd_status`.
    pub cmd_status: MfiStatus,
    /// `scsi_status`.
    pub scsi_status: u8,
    /// `target_id`.
    pub target_id: u8,
    /// `lun`.
    pub lun: u8,
    /// `cdb_len`.
    pub cdb_len: u8,
    /// `sge_count`.
    pub sge_count: u8,
    /// `context`.
    pub context: u32,
    /// `flags`.
    pub flags: u16,
    /// `timeout`.
    pub timeout: u16,
    /// `data_xferlen` (LD I/O: `lba_count`).
    pub data_xfer_len: u32,
}

/// Bytes of [`Header`].
pub const HEADER_BYTES: usize = 0x18;

impl Header {
    /// Decode the first [`HEADER_BYTES`] of a frame.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            cmd: b.u8_at(off::CMD),
            sense_len: b.u8_at(off::SENSE_LEN),
            cmd_status: MfiStatus(b.u8_at(off::CMD_STATUS)),
            scsi_status: b.u8_at(off::SCSI_STATUS),
            target_id: b.u8_at(off::TARGET_ID),
            lun: b.u8_at(off::LUN),
            cdb_len: b.u8_at(off::CDB_LEN),
            sge_count: b.u8_at(off::SGE_COUNT),
            context: b.u32_at(off::CONTEXT),
            flags: b.u16_at(off::FLAGS),
            timeout: b.u16_at(off::TIMEOUT),
            data_xfer_len: b.u32_at(off::DATA_XFER_LEN),
        }
    }
}

/// Which scatter/gather entry format a frame carries.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SgeFormat {
    /// `struct megasas_sge32`: 32-bit address, length (8 bytes).
    Sge32,
    /// `struct megasas_sge64`: 64-bit address, length (12 bytes), with
    /// `MFI_FRAME_SGL64` (`IS_DMA64`).
    Sge64,
    /// `struct megasas_sge_skinny`: 64-bit address, length, flag (16
    /// bytes), with `MFI_FRAME_SGL64 | MFI_FRAME_IEEE` (`flag_ieee`).
    Skinny,
}

impl SgeFormat {
    /// Bytes per entry.
    #[inline]
    #[must_use]
    pub const fn size(self) -> usize {
        match self {
            Self::Sge32 => 8,
            Self::Sge64 => 12,
            Self::Skinny => 16,
        }
    }
    /// The frame flags announcing this format.
    #[inline]
    #[must_use]
    pub const fn flags(self) -> u16 {
        match self {
            Self::Sge32 => flags::SGL32,
            Self::Sge64 => flags::SGL64,
            Self::Skinny => flags::SGL64 | flags::IEEE,
        }
    }
    /// Can an entry of this format address `seg`?
    #[inline]
    #[must_use]
    pub const fn reaches(self, seg: Segment) -> bool {
        match self {
            Self::Sge32 => seg.end() <= 1 << 32,
            Self::Sge64 | Self::Skinny => true,
        }
    }
    /// Write one entry for `seg` at the start of `out` (at least
    /// [`size`](Self::size) bytes).
    #[inline]
    pub fn encode(self, seg: Segment, out: &mut [u8]) {
        match self {
            Self::Sge32 => {
                out[0..4].copy_from_slice(&(seg.addr.0 as u32).to_le_bytes());
                out[4..8].copy_from_slice(&seg.len.to_le_bytes());
            }
            Self::Sge64 => {
                out[0..8].copy_from_slice(&seg.addr.0.to_le_bytes());
                out[8..12].copy_from_slice(&seg.len.to_le_bytes());
            }
            Self::Skinny => {
                out[0..8].copy_from_slice(&seg.addr.0.to_le_bytes());
                out[8..12].copy_from_slice(&seg.len.to_le_bytes());
                out[12..16].copy_from_slice(&0u32.to_le_bytes());
            }
        }
    }
    /// Read entry `i` of an SGL starting at `at` (for models and tests).
    #[must_use]
    pub fn decode<B: ByteSource + ?Sized>(self, b: &B, at: usize, i: usize) -> Segment {
        let p = at + i * self.size();
        match self {
            Self::Sge32 => Segment::new(hw::BusAddr(u64::from(b.u32_at(p))), b.u32_at(p + 4)),
            Self::Sge64 | Self::Skinny => Segment::new(hw::BusAddr(b.u64_at(p)), b.u32_at(p + 8)),
        }
    }
    /// The format a frame's `flags` announce.
    #[must_use]
    pub const fn from_flags(f: u16) -> Self {
        if f & flags::IEEE != 0 {
            Self::Skinny
        } else if f & flags::SGL64 != 0 {
            Self::Sge64
        } else {
            Self::Sge32
        }
    }
}

/// `IO_FRAME` / `PTHRU_FRAME`: where the SGL starts.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrameKind {
    /// `megasas_io_frame` (SGL at `0x28`).
    Io,
    /// `megasas_pthru_frame` (SGL at `0x30`).
    Pthru,
}

impl FrameKind {
    /// The layout a frame of `cmd` uses: `MFI_CMD_LD_READ`/`LD_WRITE` are I/O
    /// frames, every other SCSI command a pass-through frame.
    #[inline]
    #[must_use]
    pub const fn of_cmd(c: u8) -> Self {
        match c {
            cmd::LD_READ | cmd::LD_WRITE => Self::Io,
            _ => Self::Pthru,
        }
    }

    /// Offset of the SGL.
    #[inline]
    #[must_use]
    pub const fn sgl_offset(self) -> usize {
        match self {
            Self::Io => off::IO_SGL,
            Self::Pthru => off::PTHRU_SGL,
        }
    }
}

/// Entries `megasas_get_frame_count()` counts as held by the main frame.
#[inline]
#[must_use]
pub const fn in_main_frame(fmt: SgeFormat, kind: FrameKind) -> u32 {
    match (fmt, kind) {
        (SgeFormat::Skinny, _) | (SgeFormat::Sge64, FrameKind::Pthru) => 1,
        (SgeFormat::Sge64, FrameKind::Io) | (SgeFormat::Sge32, FrameKind::Pthru) => 2,
        (SgeFormat::Sge32, FrameKind::Io) => 3,
    }
}

/// `megasas_get_frame_count()`: the frames a command with `sge_count`
/// entries of `fmt` spans, 1..=8. The main frame holds 2 (`Sge64`) or 3
/// (`Sge32`) entries of an I/O frame, one fewer for a pass-through frame,
/// and one IEEE entry either way.
#[inline]
#[must_use]
pub const fn frame_count(fmt: SgeFormat, sge_count: u8, kind: FrameKind) -> u8 {
    let num_cnt = (sge_count as u32).saturating_sub(in_main_frame(fmt, kind));
    let sge_bytes = fmt.size() as u32 * num_cnt;
    let frames = sge_bytes.div_ceil(MEGAMFI_FRAME_SIZE as u32) + 1;
    if frames > 7 {
        MAX_FRAME_COUNT
    } else {
        frames as u8
    }
}

/// The most entries of `fmt` a command's frame memory of `frame_bytes`
/// holds after a `kind` header.
#[inline]
#[must_use]
pub const fn sges_that_fit(fmt: SgeFormat, kind: FrameKind, frame_bytes: usize) -> usize {
    (frame_bytes - kind.sgl_offset()) / fmt.size()
}

/// The data direction flags (`sc_data_direction`).
#[inline]
#[must_use]
pub const fn dir_flags(d: Direction) -> u16 {
    match d {
        Direction::None => flags::DIR_NONE,
        Direction::In => flags::DIR_READ,
        Direction::Out => flags::DIR_WRITE,
    }
}

/// `struct megasas_init_queue_info`: where the reply queue and its two
/// indices are.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct QueueInfo {
    /// `init_flags`.
    pub init_flags: u32,
    /// `reply_queue_entries`.
    pub reply_queue_entries: u32,
    /// `reply_queue_start_phys_addr`.
    pub reply_queue: u64,
    /// `producer_index_phys_addr`.
    pub producer: u64,
    /// `consumer_index_phys_addr`.
    pub consumer: u64,
}

impl QueueInfo {
    /// Encoded size.
    pub const SIZE: usize = 32;

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; Self::SIZE] {
        let mut b = [0u8; Self::SIZE];
        b[0..4].copy_from_slice(&self.init_flags.to_le_bytes());
        b[4..8].copy_from_slice(&self.reply_queue_entries.to_le_bytes());
        b[8..16].copy_from_slice(&self.reply_queue.to_le_bytes());
        b[16..24].copy_from_slice(&self.producer.to_le_bytes());
        b[24..32].copy_from_slice(&self.consumer.to_le_bytes());
        b
    }

    /// Decode.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B, at: usize) -> Self {
        Self {
            init_flags: b.u32_at(at),
            reply_queue_entries: b.u32_at(at + 4),
            reply_queue: b.u64_at(at + 8),
            producer: b.u64_at(at + 16),
            consumer: b.u64_at(at + 24),
        }
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}

/// `megasas_issue_init_mfi()`: the INIT frame (64 bytes) followed by its
/// queue info (in the first frame's SGL space, at `+64`), for a frame at
/// bus address `frame`. Polled: `cmd_status = 0xFF`, `DONT_POST`
/// (`megasas_issue_polled()`).
#[must_use]
pub fn init_frame(context: u32, frame: u64, info: &QueueInfo) -> [u8; 96] {
    let mut b = [0u8; 96];
    b[off::CMD] = cmd::INIT;
    b[off::CMD_STATUS] = MfiStatus::INVALID_STATUS.0;
    put32(&mut b, off::CONTEXT, context);
    put16(&mut b, off::FLAGS, flags::DONT_POST_IN_REPLY_QUEUE);
    put32(&mut b, off::DATA_XFER_LEN, QueueInfo::SIZE as u32);
    let qinfo = frame + MEGAMFI_FRAME_SIZE as u64;
    put32(&mut b, off::W18, qinfo as u32);
    put32(&mut b, off::W1C, (qinfo >> 32) as u32);
    b[64..96].copy_from_slice(&info.to_bytes());
    b
}

/// A DCMD (`struct megasas_dcmd_frame`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Dcmd {
    /// `MR_DCMD_*`.
    pub opcode: u32,
    /// The 12-byte mailbox.
    pub mbox: [u8; MFI_MBOX_SIZE],
    /// Data direction.
    pub dir: Direction,
    /// The data buffer, if any (one 32-bit entry:
    /// `megasas_set_dma_settings()` with a 32-bit coherent mask).
    pub data: Option<Segment>,
}

impl Dcmd {
    /// A DCMD with an empty mailbox and no data.
    #[must_use]
    pub const fn new(opcode: u32) -> Self {
        Self {
            opcode,
            mbox: [0; MFI_MBOX_SIZE],
            dir: Direction::None,
            data: None,
        }
    }
    /// With mailbox byte `i` set.
    #[must_use]
    pub const fn with_mbox(mut self, i: usize, v: u8) -> Self {
        self.mbox[i] = v;
        self
    }
    /// With `seg` read from the firmware.
    #[must_use]
    pub const fn reading(mut self, seg: Segment) -> Self {
        self.dir = Direction::In;
        self.data = Some(seg);
        self
    }

    /// Encode as a polled frame (`cmd_status = 0xFF`, `DONT_POST`):
    /// the 64-byte main frame, its data as one 32-bit entry.
    #[must_use]
    pub fn encode(&self, context: u32) -> [u8; MEGAMFI_FRAME_SIZE] {
        self.encode_with(context, SgeFormat::Sge32)
    }

    /// [`encode`](Self::encode) with the data entry in `fmt`
    /// (`megasas_set_dma_settings()`: `Sge64` under a 64-bit consistent
    /// mask, `Sge32` otherwise).
    #[must_use]
    pub fn encode_with(&self, context: u32, fmt: SgeFormat) -> [u8; MEGAMFI_FRAME_SIZE] {
        let mut b = [0u8; MEGAMFI_FRAME_SIZE];
        b[off::CMD] = cmd::DCMD;
        b[off::CMD_STATUS] = MfiStatus::INVALID_STATUS.0;
        put32(&mut b, off::CONTEXT, context);
        let mut f = dir_flags(self.dir) | flags::DONT_POST_IN_REPLY_QUEUE;
        if let Some(seg) = self.data {
            b[off::SGE_COUNT] = 1;
            put32(&mut b, off::DATA_XFER_LEN, seg.len);
            fmt.encode(seg, &mut b[off::IO_SGL..]);
            f |= fmt.flags();
        }
        put16(&mut b, off::FLAGS, f);
        put32(&mut b, off::W18, self.opcode);
        b[off::DCMD_MBOX..off::DCMD_MBOX + MFI_MBOX_SIZE].copy_from_slice(&self.mbox);
        b
    }

    /// Decode a DCMD frame (for models).
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        let f = b.u16_at(off::FLAGS);
        let dir = match f & flags::DIR_BOTH {
            flags::DIR_READ => Direction::In,
            flags::DIR_WRITE => Direction::Out,
            _ => Direction::None,
        };
        let data = (b.u8_at(off::SGE_COUNT) > 0)
            .then(|| SgeFormat::from_flags(f).decode(b, off::IO_SGL, 0));
        Self {
            opcode: b.u32_at(off::W18),
            mbox: b.array_at::<MFI_MBOX_SIZE>(off::DCMD_MBOX),
            dir,
            data,
        }
    }
}

/// `struct megasas_abort_frame`: abort the command with `abort_context`
/// whose frame is at `abort_frame` (`megasas_issue_blocked_abort_cmd()`).
#[must_use]
pub fn abort_frame(context: u32, abort_context: u32, abort_frame: u64) -> [u8; 64] {
    let mut b = [0u8; 64];
    b[off::CMD] = cmd::ABORT;
    b[off::CMD_STATUS] = MfiStatus::INVALID_STATUS.0;
    put32(&mut b, off::CONTEXT, context);
    put16(&mut b, off::FLAGS, flags::DONT_POST_IN_REPLY_QUEUE);
    put32(&mut b, off::W18, abort_context);
    put32(&mut b, off::W20, abort_frame as u32);
    put32(&mut b, off::W20 + 4, (abort_frame >> 32) as u32);
    b
}

/// What `megasas_build_ldio()` takes from a READ/WRITE CDB.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LdIo {
    /// `MFI_CMD_LD_WRITE` (opcode bit 1 set) or `MFI_CMD_LD_READ`.
    pub write: bool,
    /// `start_lba_hi:start_lba_lo`.
    pub lba: u64,
    /// `lba_count`.
    pub blocks: u32,
    /// `access_byte`: CDB byte 1, except for 6-byte CDBs.
    pub access_byte: u8,
}

/// READ (12) (`scsi_proto.h` `READ_12`; not in `scsi::cdb::opcode`).
pub const READ_12: u8 = 0xa8;
/// WRITE (12) (`WRITE_12`).
pub const WRITE_12: u8 = 0xaa;

/// Is this one of the CDBs `megasas_cmd_type()` sends as LD I/O
/// (READ/WRITE 6, 10, 12, 16)?
#[inline]
#[must_use]
pub const fn is_read_write(op: u8) -> bool {
    matches!(
        op,
        opcode::READ_10
            | opcode::WRITE_10
            | READ_12
            | WRITE_12
            | opcode::READ_6
            | opcode::WRITE_6
            | opcode::READ_16
            | opcode::WRITE_16
    )
}

/// `megasas_build_ldio()`'s CDB parsing: `None` for a CDB that is not
/// READ/WRITE 6/10/12/16 or whose length is not 6, 10, 12 or 16.
#[must_use]
pub fn ld_io(cdb: &Cdb) -> Option<LdIo> {
    let c = &cdb.bytes;
    if !is_read_write(c[0]) {
        return None;
    }
    let be32 = |i: usize| u32::from_be_bytes([c[i], c[i + 1], c[i + 2], c[i + 3]]);
    let write = c[0] & 0x02 != 0;
    let (lba, blocks) = match cdb.len {
        6 => (
            // linux: start_lba_lo &= 0x1FFFFF
            u64::from((u32::from(c[1]) << 16 | u32::from(c[2]) << 8 | u32::from(c[3])) & 0x1F_FFFF),
            u32::from(c[4]),
        ),
        10 => (
            u64::from(be32(2)),
            u32::from(u16::from_be_bytes([c[7], c[8]])),
        ),
        12 => (u64::from(be32(2)), be32(6)),
        16 => (u64::from(be32(2)) << 32 | u64::from(be32(6)), be32(10)),
        _ => return None,
    };
    Some(LdIo {
        write,
        lba,
        blocks,
        access_byte: if cdb.len == 6 { 0 } else { c[1] },
    })
}

/// Everything a SCSI frame needs besides its SGL.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScsiFrame {
    /// The frame's `cmd`: `LD_READ`/`LD_WRITE` (an [`LdIo`]),
    /// `LD_SCSI_IO` or `PD_SCSI_IO` (pass-through).
    pub cmd: u8,
    /// `target_id`: the LD target id or the PD device index.
    pub target: u8,
    /// `lun` (pass-through only).
    pub lun: u8,
    /// The CDB.
    pub cdb: Cdb,
    /// Data direction.
    pub dir: Direction,
    /// Bytes of data (`scsi_bufflen`; pass-through `data_xfer_len`).
    pub data_len: u32,
    /// The sense buffer (below 4 GiB for LD I/O, which carries only the
    /// low half).
    pub sense: u64,
}

impl ScsiFrame {
    /// The frame layout this command uses.
    #[inline]
    #[must_use]
    pub const fn kind(&self) -> FrameKind {
        FrameKind::of_cmd(self.cmd)
    }

    /// `megasas_build_ldio()` / `megasas_build_dcdb()`: write the frame
    /// header and the SGL of `segs` into `out` (whose length bounds the
    /// SGL). Returns the bytes written and the frame count; `None` if
    /// the SGL does not fit `out` or the CDB is too long.
    #[inline]
    pub fn encode(
        &self,
        context: u32,
        fmt: SgeFormat,
        segs: &[Segment],
        out: &mut [u8],
    ) -> Option<(usize, u8)> {
        let kind = self.kind();
        let sgl = kind.sgl_offset();
        let end = sgl + segs.len() * fmt.size();
        if end > out.len() || segs.len() > usize::from(u8::MAX) || self.cdb.len > 16 {
            return None;
        }
        out[..sgl.max(MEGAMFI_FRAME_SIZE)].fill(0);
        out[off::CMD] = self.cmd;
        out[off::SENSE_LEN] = SCSI_SENSE_BUFFERSIZE;
        out[off::TARGET_ID] = self.target;
        out[off::SGE_COUNT] = segs.len() as u8;
        put32(out, off::CONTEXT, context);
        put16(out, off::FLAGS, dir_flags(self.dir) | fmt.flags());
        match kind {
            FrameKind::Io => {
                let io = ld_io(&self.cdb)?;
                out[off::LUN] = io.access_byte;
                put32(out, off::DATA_XFER_LEN, io.blocks);
                // linux: megasas_build_ldio(): sense_buf_phys_addr_hi = 0
                put32(out, off::W18, self.sense as u32);
                put32(out, off::W20, io.lba as u32);
                put32(out, off::W24, (io.lba >> 32) as u32);
            }
            FrameKind::Pthru => {
                out[off::LUN] = self.lun;
                out[off::CDB_LEN] = self.cdb.len;
                put32(out, off::DATA_XFER_LEN, self.data_len);
                put32(out, off::W18, self.sense as u32);
                put32(out, off::W1C, (self.sense >> 32) as u32);
                out[off::W20..off::W20 + 16].copy_from_slice(&self.cdb.bytes);
            }
        }
        for (i, s) in segs.iter().enumerate() {
            fmt.encode(*s, &mut out[sgl + i * fmt.size()..]);
        }
        Some((end, frame_count(fmt, segs.len() as u8, kind)))
    }
}

/// What a SCSI command's completion means (`megasas_complete_cmd()` for
/// `LD_READ`, `LD_WRITE`, `LD_SCSI_IO` and `PD_SCSI_IO`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Outcome {
    /// `DID_OK` with this SAM status. `sense` is set for CHECK CONDITION
    /// after `MFI_STAT_SCSI_DONE_WITH_ERROR`: Linux copies `sense_len`
    /// bytes of the command's sense buffer.
    Done {
        /// SAM status.
        status: scsi::Status,
        /// Sense data is worth reading.
        sense: bool,
    },
    /// `DID_ERROR` with this SAM status (`MFI_STAT_SCSI_IO_FAILED`,
    /// `MFI_STAT_LD_INIT_IN_PROGRESS`, where a `scsi_status` of `0xf0`
    /// means CHECK CONDITION; any other MFI status carries GOOD).
    Error {
        /// The MFI status.
        mfi: MfiStatus,
        /// SAM status.
        status: scsi::Status,
    },
    /// `DID_BAD_TARGET` (`MFI_STAT_LD_OFFLINE`, `MFI_STAT_DEVICE_NOT_FOUND`).
    BadTarget {
        /// The MFI status.
        mfi: MfiStatus,
    },
    /// `DID_IMM_RETRY`: the firmware's configuration changed under the
    /// command (`MFI_STAT_CONFIG_SEQ_MISMATCH`, Fusion's `map_cmd_status()`).
    Retry,
    /// `DID_REQUEUE`: the command was returned unfinished by an online
    /// controller reset (Fusion's `megasas_reset_fusion()` →
    /// `megasas_check_mpio_paths()`); submit it again.
    Requeue,
}

impl Outcome {
    /// `megasas_complete_cmd()`'s status switch.
    #[must_use]
    pub const fn decide(cmd_status: MfiStatus, scsi_status: u8) -> Self {
        match cmd_status.0 {
            0x00 => Self::Done {
                status: scsi::Status::Good,
                sense: false,
            },
            0x2e | 0x18 => Self::Error {
                mfi: cmd_status,
                status: if scsi_status == 0xf0 {
                    scsi::Status::CheckCondition
                } else {
                    scsi::Status::from_raw(scsi_status)
                },
            },
            0x2d => {
                let status = scsi::Status::from_raw(scsi_status);
                Self::Done {
                    status,
                    sense: matches!(status, scsi::Status::CheckCondition),
                }
            }
            0x33 | 0x0c => Self::BadTarget { mfi: cmd_status },
            _ => Self::Error {
                mfi: cmd_status,
                status: scsi::Status::Good,
            },
        }
    }

    /// Fusion's `map_cmd_status()`: [`decide`](Self::decide), plus
    /// `MFI_STAT_CONFIG_SEQ_MISMATCH` → [`Retry`](Self::Retry).
    #[must_use]
    pub const fn decide_fusion(status: MfiStatus, ex_status: u8) -> Self {
        if status.0 == MfiStatus::CONFIG_SEQ_MISMATCH.0 {
            Self::Retry
        } else {
            Self::decide(status, ex_status)
        }
    }

    /// `DID_OK` and GOOD.
    #[inline]
    #[must_use]
    pub const fn is_good(&self) -> bool {
        matches!(
            self,
            Self::Done {
                status: scsi::Status::Good,
                ..
            }
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hw::BusAddr;
    use proptest::prelude::*;
    use scsi::cdb::Command;
    use std::vec::Vec;

    #[test]
    fn frame_counts_match_linux() {
        // 64-bit, I/O frame: 2 in the main frame, 5 more per extra frame.
        assert_eq!(frame_count(SgeFormat::Sge64, 0, FrameKind::Io), 1);
        assert_eq!(frame_count(SgeFormat::Sge64, 2, FrameKind::Io), 1);
        assert_eq!(frame_count(SgeFormat::Sge64, 3, FrameKind::Io), 2);
        assert_eq!(frame_count(SgeFormat::Sge64, 7, FrameKind::Io), 2);
        assert_eq!(frame_count(SgeFormat::Sge64, 8, FrameKind::Io), 3);
        assert_eq!(frame_count(SgeFormat::Sge32, 3, FrameKind::Io), 1);
        assert_eq!(frame_count(SgeFormat::Sge32, 2, FrameKind::Pthru), 1);
        assert_eq!(frame_count(SgeFormat::Skinny, 1, FrameKind::Pthru), 1);
        assert_eq!(frame_count(SgeFormat::Skinny, 5, FrameKind::Io), 2);
        assert_eq!(frame_count(SgeFormat::Skinny, 80, FrameKind::Io), 8);
    }

    #[test]
    fn ld_io_from_cdbs() {
        let r10 = Command::read10(0x1234_5678, 9, false, 512).cdb;
        assert_eq!(
            ld_io(&r10),
            Some(LdIo {
                write: false,
                lba: 0x1234_5678,
                blocks: 9,
                access_byte: 0
            })
        );
        let w16 = Command::write16(0x1_0000_0002, 3, true, 512).cdb;
        let io = ld_io(&w16).unwrap();
        assert!(io.write);
        assert_eq!((io.lba, io.blocks), (0x1_0000_0002, 3));
        assert_eq!(io.access_byte, w16.bytes[1]);
        let w6 = Cdb::from_bytes(&[opcode::WRITE_6, 0xff, 0x12, 0x34, 7, 0]);
        let io = ld_io(&w6).unwrap();
        assert_eq!((io.lba, io.blocks, io.access_byte), (0x1f_1234, 7, 0));
        assert!(ld_io(&Command::inquiry(36).cdb).is_none());
    }

    #[test]
    fn outcomes_match_megasas_complete_cmd() {
        assert!(Outcome::decide(MfiStatus::OK, 0).is_good());
        assert_eq!(
            Outcome::decide(MfiStatus::SCSI_DONE_WITH_ERROR, 2),
            Outcome::Done {
                status: scsi::Status::CheckCondition,
                sense: true
            }
        );
        assert_eq!(
            Outcome::decide(MfiStatus::SCSI_IO_FAILED, 0xf0),
            Outcome::Error {
                mfi: MfiStatus::SCSI_IO_FAILED,
                status: scsi::Status::CheckCondition
            }
        );
        assert_eq!(
            Outcome::decide(MfiStatus::LD_OFFLINE, 0),
            Outcome::BadTarget {
                mfi: MfiStatus::LD_OFFLINE
            }
        );
    }

    #[test]
    fn init_and_dcmd_layouts() {
        let info = QueueInfo {
            init_flags: 0,
            reply_queue_entries: 1008,
            reply_queue: 0x1000,
            producer: 0x2000,
            consumer: 0x2040,
        };
        let f = init_frame(7, 0x8000, &info);
        let h = Header::parse(&f[..]);
        assert_eq!(h.cmd, cmd::INIT);
        assert_eq!(h.cmd_status, MfiStatus::INVALID_STATUS);
        assert_eq!(h.context, 7);
        assert_eq!(h.data_xfer_len, 32);
        assert_eq!(f[..].u32_at(0x18), 0x8040);
        assert_eq!(QueueInfo::parse(&f[..], 64), info);

        let d = Dcmd::new(0x0101_0000)
            .with_mbox(0, 1)
            .reading(Segment::new(BusAddr(0x4000), 2384));
        let b = d.encode(3);
        assert_eq!(Dcmd::parse(&b[..]), d);
        assert_eq!(Header::parse(&b[..]).sge_count, 1);
        assert_eq!(
            Header::parse(&b[..]).flags,
            flags::DIR_READ | flags::DONT_POST_IN_REPLY_QUEUE
        );
    }

    proptest! {
        /// Every SGE format round-trips through encode/decode.
        #[test]
        fn sge_roundtrip(addr in any::<u64>(), len in any::<u32>(), f in 0u8..3) {
            let fmt = [SgeFormat::Sge32, SgeFormat::Sge64, SgeFormat::Skinny][f as usize];
            let addr = if fmt == SgeFormat::Sge32 { addr & 0xffff_ffff } else { addr };
            let seg = Segment::new(BusAddr(addr), len);
            let mut b = [0u8; 16];
            fmt.encode(seg, &mut b);
            prop_assert_eq!(fmt.decode(&b[..], 0, 0), seg);
            prop_assert_eq!(SgeFormat::from_flags(fmt.flags()), fmt);
        }

        /// The frame count covers the SGL: count * 64 bytes hold the
        /// header and every entry, unless capped at 8; and one frame
        /// fewer would not.
        #[test]
        fn frame_count_covers_the_sgl(n in 0u8..=255, f in 0u8..3, pthru in any::<bool>()) {
            let fmt = [SgeFormat::Sge32, SgeFormat::Sge64, SgeFormat::Skinny][f as usize];
            let kind = if pthru { FrameKind::Pthru } else { FrameKind::Io };
            let c = frame_count(fmt, n, kind);
            prop_assert!((1..=8).contains(&c));
            // Linux counts the SGEs past those the main frame "holds"
            // (it assumes 64 bytes of main frame minus the header).
            let need = (usize::from(n) * fmt.size()).saturating_sub(
                match (fmt, kind) {
                    (SgeFormat::Skinny, _) | (SgeFormat::Sge64, FrameKind::Pthru) => 1,
                    (SgeFormat::Sge64, FrameKind::Io) | (SgeFormat::Sge32, FrameKind::Pthru) => 2,
                    (SgeFormat::Sge32, FrameKind::Io) => 3,
                } * fmt.size());
            let extra = need.div_ceil(64);
            prop_assert_eq!(usize::from(c), (extra + 1).min(8));
        }

        /// LD I/O fields equal the CDB builders' inputs.
        #[test]
        fn ld_io_inverts_the_builders(lba in any::<u64>(), n in any::<u32>(), w in any::<bool>()) {
            let c = if w { Command::write16(lba, n, false, 512) } else { Command::read16(lba, n, false, 512) };
            let io = ld_io(&c.cdb).unwrap();
            prop_assert_eq!((io.write, io.lba, io.blocks), (w, lba, n));
            let lba32 = lba as u32;
            let n16 = n as u16;
            let c = if w { Command::write10(lba32, n16, false, 512) } else { Command::read10(lba32, n16, false, 512) };
            let io = ld_io(&c.cdb).unwrap();
            prop_assert_eq!((io.write, io.lba, io.blocks), (w, u64::from(lba32), u32::from(n16)));
        }

        /// A SCSI frame's header and SGL decode back to its inputs.
        #[test]
        fn scsi_frame_roundtrip(target in any::<u8>(), lun in 0u8..8, nseg in 0usize..20, len in 1u32..65536) {
            let segs: Vec<Segment> = (0..nseg).map(|i| Segment::new(BusAddr(0x10_0000 + i as u64 * 0x1000), len)).collect();
            let f = ScsiFrame { cmd: cmd::LD_SCSI_IO, target, lun, cdb: Command::inquiry(36).cdb, dir: Direction::In, data_len: 36, sense: 0x9000 };
            let mut out = [0u8; MFI_FRAME_BYTES];
            let (n, c) = f.encode(5, SgeFormat::Skinny, &segs, &mut out).unwrap();
            prop_assert_eq!(n, off::PTHRU_SGL + nseg * 16);
            prop_assert_eq!(c, frame_count(SgeFormat::Skinny, nseg as u8, FrameKind::Pthru));
            let h = Header::parse(&out[..]);
            prop_assert_eq!((h.cmd, h.target_id, h.lun, h.sge_count as usize, h.context), (cmd::LD_SCSI_IO, target, lun, nseg, 5));
            for (i, s) in segs.iter().enumerate() {
                prop_assert_eq!(SgeFormat::Skinny.decode(&out[..], off::PTHRU_SGL, i), *s);
            }
        }
    }
}
