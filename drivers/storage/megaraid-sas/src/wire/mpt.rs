//! The Fusion (MPT) interface's wire formats (`megaraid_sas_fusion.h`):
//! MegaRAID's request descriptor types, the 256-byte RAID SCSI I/O
//! request (`struct MPI2_RAID_SCSI_IO_REQUEST`) with its RAID context (v1
//! `RAID_CONTEXT`, v2 `RAID_CONTEXT_G35`) and IEEE scatter/gather list,
//! the MFI pass-through request, the IOC INIT request as
//! `megasas_ioc_init_fusion()` fills it, the RDPQ array, and the
//! queue-size arithmetic of `megasas_configure_queue_sizes()`.
//!
//! What is MPI 2's rather than MegaRAID's (the descriptor words, the
//! reply descriptor rules, `MPI2_IOC_INIT_REQUEST`, IEEE elements, the
//! SCSI IO header offsets) is `halos-mpi2`.
//!
//! Every builder writes little-endian bytes into a caller slice; every
//! decoder reads through [`ByteSource`].

use hw::{ByteSource, Segment};
use mpi2::desc::RequestWord;
use mpi2::hdr;
use mpi2::ioc_init::{IOC_INIT_REQUEST_BYTES, IocInit, MPI2_VERSION};
use mpi2::scsi_io::{self, control};
use mpi2::sge::{IEEE_SGE_BYTES, IeeeSge, ieee, ieee_element, mpi};
use scsi::cdb::{Cdb, Direction};

use crate::quirks::{FusionInfo, RaidContext};
use crate::wire::frame::is_read_write;

/// `MEGA_MPI2_RAID_DEFAULT_IO_FRAME_SIZE`: bytes per request frame; the
/// firmware finds SMID `n`'s frame at `base + n * 256`.
pub const IO_FRAME_SIZE: usize = 256;
/// `MEGASAS_CHAIN_FRAME_SZ_MIN`: the chain frame this driver gives every
/// command (the smallest any firmware takes).
pub const CHAIN_FRAME_BYTES: usize = 1024;
/// `fusion->max_sge_in_main_msg`: entries that fit after the SGL offset.
pub const MAX_SGE_IN_MAIN: usize = (IO_FRAME_SIZE - off::SGL) / IEEE_SGE_BYTES;
/// `fusion->max_sge_in_chain` for [`CHAIN_FRAME_BYTES`].
pub const MAX_SGE_IN_CHAIN: usize = CHAIN_FRAME_BYTES / IEEE_SGE_BYTES;
/// `instance->max_num_sge` for [`CHAIN_FRAME_BYTES`]:
/// `rounddown_pow_of_two(main + chain - 2)`.
pub const MAX_NUM_SGE: usize = rounddown_pow2(MAX_SGE_IN_MAIN + MAX_SGE_IN_CHAIN - 2);
/// `fusion->chain_offset_io_request`: the chain element is the last
/// entry of the main frame (in 16-byte units).
pub const CHAIN_OFFSET_IO_REQUEST: u8 = ((IO_FRAME_SIZE - IEEE_SGE_BYTES) / 16) as u8;
/// `fusion->chain_offset_mfi_pthru`: the SGL offset in 16-byte units.
pub const CHAIN_OFFSET_MFI_PTHRU: u8 = (off::SGL / 16) as u8;
/// `SCSI_SENSE_BUFFERSIZE`.
pub const SENSE_BUFFER_SIZE: u8 = 96;
/// `instance->mfi_frame_size` on Fusion (`(3 + 1) * MEGAMFI_FRAME_SIZE`).
pub const MFI_FRAME_SIZE: u32 = 256;
/// `MEGASAS_FUSION_INTERNAL_CMDS`.
pub const FUSION_INTERNAL_CMDS: u16 = 8;
/// `MEGASAS_FUSION_IOCTL_CMDS`.
pub const FUSION_IOCTL_CMDS: u16 = 3;
/// `MAX_PHYSICAL_DEVICES`.
pub const MAX_PHYSICAL_DEVICES: u16 = 256;
/// `MR_DEVHANDLE_INVALID`.
pub const MR_DEVHANDLE_INVALID: u16 = 0xFFFF;

const fn rounddown_pow2(n: usize) -> usize {
    if n == 0 {
        0
    } else {
        1 << (usize::BITS - 1 - n.leading_zeros())
    }
}

/// MegaRAID's own request functions (`io_request->Function`); the MPI
/// ones are `mpi2::function`.
pub mod function {
    /// `MEGASAS_MPI2_FUNCTION_PASSTHRU_IO_REQUEST`: an MFI frame by chain.
    pub const PASSTHRU_IO_REQUEST: u8 = 0xF0;
    /// `MEGASAS_MPI2_FUNCTION_LD_IO_REQUEST`: the firmware path.
    pub const LD_IO_REQUEST: u8 = 0xF1;
}

// MegaRAID's request descriptor types (`*_DESCRIPT_FLAGS_*`), unshifted:
// `RequestFlags` is the type shifted left by
// `MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_SHIFT` (see `request`).
/// `MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO`.
pub const MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO: u8 = 0x00;
/// `MEGASAS_REQ_DESCRIPT_FLAGS_MFA`: an MFI frame address.
pub const MEGASAS_REQ_DESCRIPT_FLAGS_MFA: u8 = 0x1;
/// `MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK`.
pub const MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK: u8 = 0x2;
/// `MPI2_REQ_DESCRIPT_FLAGS_FP_IO` (`megaraid_sas_fusion.h`'s unshifted
/// value of `MPI25_REQ_DESCRIPT_FLAGS_FAST_PATH_SCSI_IO`).
pub const MPI2_REQ_DESCRIPT_FLAGS_FP_IO: u8 = 0x06;
/// `MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO`.
pub const MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO: u8 = 0x7;
/// `MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_SHIFT`.
pub const MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_SHIFT: u8 = 1;
/// `MPI2_REQ_DESCRIPT_FLAGS_TYPE_MASK` as `megaraid_sas_fusion.h`
/// defines it (unshifted, three bits).
pub const MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_MASK: u8 = 0x7;

/// `MPI25_SAS_DEVICE0_FLAGS_ENABLED_FAST_PATH` (`IoFlags`).
pub const MPI25_SAS_DEVICE0_FLAGS_ENABLED_FAST_PATH: u16 = 0x4000;

/// `MPI2_TYPE_CUDA`.
pub const MPI2_TYPE_CUDA: u8 = 0x2;
/// `MR_RL_FLAGS_GRANT_DESTINATION_CPU0`.
pub const MR_RL_FLAGS_GRANT_DESTINATION_CPU0: u8 = 0x00;
/// `MR_RL_FLAGS_GRANT_DESTINATION_CUDA`.
pub const MR_RL_FLAGS_GRANT_DESTINATION_CUDA: u8 = 0x80;
/// `MR_RL_FLAGS_SEQ_NUM_ENABLE`.
pub const MR_RL_FLAGS_SEQ_NUM_ENABLE: u8 = 0x8;
/// `REGION_TYPE_UNUSED`.
pub const REGION_TYPE_UNUSED: u8 = 0;
/// `MR_RAID_FLAGS_IO_SUB_TYPE_SYSTEM_PD`.
pub const MR_RAID_FLAGS_IO_SUB_TYPE_SYSTEM_PD: u8 = 1;
/// `MR_RAID_CTX_RAID_FLAGS_IO_SUB_TYPE_SHIFT`.
pub const MR_RAID_CTX_RAID_FLAGS_IO_SUB_TYPE_SHIFT: u8 = 4;
/// `RAID_CONTEXT_NSEG_SHIFT`.
pub const RAID_CONTEXT_NSEG_SHIFT: u16 = 4;
/// `RAID_CONTEXT_TYPE_SHIFT`.
pub const RAID_CONTEXT_TYPE_SHIFT: u16 = 0;
/// `MR_RAID_CTX_ROUTINGFLAGS_SQN_SHIFT`.
pub const MR_RAID_CTX_ROUTINGFLAGS_SQN_SHIFT: u16 = 4;

/// `MPI2_HEADER_VERSION` as `megaraid_sas_fusion.h` defines it.
pub const MPI2_HEADER_VERSION: u16 = 0x1000;
/// `MR_DEFAULT_NVME_PAGE_SHIFT`: `HostPageSize`.
pub const MR_DEFAULT_NVME_PAGE_SHIFT: u8 = 12;
/// `RDPQ_MAX_INDEX_IN_ONE_CHUNK`: reply queues that must share their
/// upper 32 address bits.
pub const RDPQ_MAX_INDEX_IN_ONE_CHUNK: usize = 16;

/// Byte offsets in `struct MPI2_RAID_SCSI_IO_REQUEST` past the MPI SCSI
/// IO header (whose fields are `mpi2::scsi_io::off` and `mpi2::hdr`):
/// the RAID context sits where an MPI SGL would start.
pub mod off {
    /// `RaidContext`.
    pub const RAID_CONTEXT: usize = 0x60;
    /// `SGL`.
    pub const SGL: usize = 0x80;
}

/// Byte offsets in the RAID context (relative to [`off::RAID_CONTEXT`]).
/// Where v1 and v2 differ, both are named.
pub mod ctx {
    /// v1 `type:4 | nseg:4`; v2 `nseg_type` (`u16`).
    pub const TYPE_NSEG: usize = 0x00;
    /// `timeout_value`.
    pub const TIMEOUT: usize = 0x02;
    /// v1 `reg_lock_flags`; v2 `routing_flags` (`u16`).
    pub const REG_LOCK_FLAGS: usize = 0x04;
    /// `virtual_disk_tgt_id`.
    pub const VD_TGT_ID: usize = 0x06;
    /// `reg_lock_row_lba`.
    pub const REG_LOCK_ROW_LBA: usize = 0x08;
    /// `reg_lock_length`.
    pub const REG_LOCK_LENGTH: usize = 0x10;
    /// `ex_status` (both layouts).
    pub const EX_STATUS: usize = 0x16;
    /// `status` (both layouts).
    pub const STATUS: usize = 0x17;
    /// `raid_flags` (both layouts).
    pub const RAID_FLAGS: usize = 0x18;
    /// v1 `num_sge`; v2 `span_arm`.
    pub const NUM_SGE_V1: usize = 0x19;
    /// `config_seq_num`.
    pub const CONFIG_SEQ_NUM: usize = 0x1A;
    /// v2 `u.bytes[0..2]`: `num_sge:12`, `stream_detected:1`.
    pub const NUM_SGE_V2: usize = 0x1C;
    /// v1 `num_sge_ext`.
    pub const NUM_SGE_EXT_V1: usize = 0x1E;
}

/// A request descriptor of MegaRAID type `kind` (`*_DESCRIPT_FLAGS_*`,
/// unshifted) as the 64-bit word posted
/// (`union MEGASAS_REQUEST_DESCRIPTOR_UNION`, the `SCSIIO` view).
#[inline]
#[must_use]
pub const fn request(kind: u8, msix: u8, smid: u16, dev_handle: u16) -> RequestWord {
    RequestWord {
        flags: kind << MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_SHIFT,
        msix,
        smid,
        dev_handle,
    }
}

/// The MegaRAID type of a posted descriptor (`RequestFlags >> 1`, three
/// bits).
#[inline]
#[must_use]
pub const fn request_kind(d: RequestWord) -> u8 {
    (d.flags >> MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_SHIFT) & MEGASAS_REQ_DESCRIPT_FLAGS_TYPE_MASK
}

/// `fusion->reply_q_depth` (`megasas_configure_queue_sizes()`):
/// `2 * roundup(max_fw_cmds + 1, 16)`.
#[inline]
#[must_use]
pub const fn reply_q_depth(max_fw_cmds: u16) -> u32 {
    2 * (max_fw_cmds as u32 + 1).div_ceil(16) * 16
}

/// The next reply index (`last_reply_idx++`, wrapping at the depth).
#[inline]
#[must_use]
pub const fn next_reply_index(i: u32, depth: u32) -> u32 {
    if i + 1 >= depth { 0 } else { i + 1 }
}

/// Where and what `complete_cmd_fusion()` writes to tell the firmware how
/// far reply queue `msix` was consumed: `(register index into
/// SUP_REPLY_POST_HOST_INDEX or None for REPLY_POST_HOST_INDEX, value)`.
#[inline]
#[must_use]
pub const fn host_index_write(msix: u8, index: u32, combined: bool) -> (Option<usize>, u32) {
    if combined {
        (Some(msix as usize / 8), ((msix as u32 & 0x7) << 24) | index)
    } else {
        (None, (msix as u32) << 24 | index)
    }
}

/// `megasas_fusion_update_can_queue(PROBE_CONTEXT)`: the firmware's
/// command count (from scratch pad 2 where the generation fills it,
/// else the status word), minus one so the reply queue stays one larger
/// than the commands sent. Returns `(max_fw_cmds, ldio_threshold)`.
#[inline]
#[must_use]
pub const fn fusion_can_queue(status_cmds: u16, sp2: u32, generation: &FusionInfo) -> (u16, u16) {
    let cur = if generation.scratch_pad2_depth {
        (sp2 & 0xFFFF) as u16
    } else {
        0
    };
    let (cmds, threshold) = if cur == 0 {
        (status_cmds, 0)
    } else {
        (cur, status_cmds.saturating_sub(FUSION_IOCTL_CMDS))
    };
    (cmds.saturating_sub(1), threshold)
}

/// The fields of one request this module encodes, besides its SGL.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoRequest {
    /// Logical drive or system PD.
    pub logical: bool,
    /// `MEGASAS_DEV_INDEX()`: LD target id or PD device index.
    pub device: u16,
    /// The LUN (`LUN[1]` of non-LD-I/O requests).
    pub lun: u8,
    /// The CDB.
    pub cdb: Cdb,
    /// Data direction.
    pub dir: Direction,
    /// `scsi_bufflen()`.
    pub data_len: u32,
    /// The sense buffer's bus address (the low half is in the frame; the
    /// high half is the IOC INIT's `SenseBufferAddressHigh`).
    pub sense: u64,
    /// The request's chain frame ([`CHAIN_FRAME_BYTES`]).
    pub chain: u64,
    /// The OS timeout in seconds (`scsi_cmd_to_rq(scmd)->timeout / HZ`).
    pub timeout_s: u16,
}

/// How a request goes (`megasas_cmd_type()` and the build functions'
/// fast-path decisions without a RAID map).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Path {
    /// `READ_WRITE_LDIO` through the firmware (`fast_path_io == 0`).
    LdIo,
    /// `NON_READ_WRITE_LDIO` through the firmware.
    LdNonRw,
    /// A system PD by fast path (`megasas_build_syspd_fusion(.., true)`).
    PdFastPath,
}

impl IoRequest {
    /// `megasas_cmd_type()` with this driver's (map-less) fast-path rules.
    #[inline]
    #[must_use]
    pub const fn path(&self) -> Path {
        if self.logical {
            if is_read_write(self.cdb.bytes[0]) {
                Path::LdIo
            } else {
                Path::LdNonRw
            }
        } else {
            Path::PdFastPath
        }
    }
}

fn put16(b: &mut [u8], at: usize, v: u16) {
    b[at..at + 2].copy_from_slice(&v.to_le_bytes());
}
fn put32(b: &mut [u8], at: usize, v: u32) {
    b[at..at + 4].copy_from_slice(&v.to_le_bytes());
}
fn or16(b: &mut [u8], at: usize, v: u16) {
    let cur = u16::from_le_bytes([b[at], b[at + 1]]);
    put16(b, at, cur | v);
}

/// One IEEE 64-bit entry (`struct MPI25_IEEE_SGE_CHAIN64`, no
/// `NextChainOffset`) at `at`.
#[inline]
fn put_ieee_sge(b: &mut [u8], at: usize, addr: u64, len: u32, flags: u8) {
    b[at..at + IEEE_SGE_BYTES].copy_from_slice(&ieee_element(flags, 0, len, addr));
}

/// Read entry `i` of the list at `at` (for models and tests): address,
/// length, flags.
#[must_use]
pub fn ieee_sge<B: ByteSource + ?Sized>(b: &B, at: usize, i: usize) -> (u64, u32, u8) {
    let e = IeeeSge::parse(b, at + i * IEEE_SGE_BYTES);
    (e.addr, e.len, e.flags)
}

/// What [`encode_io`] produced.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Encoded {
    /// The descriptor to post (SMID and MSI-X index are the caller's).
    pub kind: u8,
    /// `DevHandle` for the descriptor.
    pub dev_handle: u16,
    /// Bytes of the chain frame used (0 when the SGL fits the frame).
    pub chain_bytes: usize,
}

/// `megasas_build_io_fusion()` for this driver's paths: the 256-byte
/// request frame of `req` over `segs` into `frame`, the SGL entries past
/// the main frame into `chain` (at least
/// `(segs - MAX_SGE_IN_MAIN + 1) * 16` bytes). `None` with more segments
/// than [`MAX_NUM_SGE`] or a CDB over 16 bytes (`MEGASAS_FP_CMD_LEN`
/// would take 32, but `scsi::Cdb` holds 16).
#[must_use]
pub fn encode_io(
    generation: &FusionInfo,
    req: &IoRequest,
    segs: &[Segment],
    frame: &mut [u8; IO_FRAME_SIZE],
    chain: &mut [u8],
) -> Option<Encoded> {
    if segs.len() > MAX_NUM_SGE || req.cdb.len > 16 {
        return None;
    }
    frame.fill(0);
    let rc = off::RAID_CONTEXT;
    // linux: megasas_build_io_fusion(): the CDB; IoFlags = cmd_len.
    frame[scsi_io::off::CDB..scsi_io::off::CDB + 16].copy_from_slice(&req.cdb.bytes);
    put16(frame, scsi_io::off::IO_FLAGS, u16::from(req.cdb.len));
    put32(frame, scsi_io::off::DATA_LENGTH, req.data_len);
    let v2 = matches!(generation.raid_context, RaidContext::V2);
    let (kind, dev_handle) = match req.path() {
        Path::LdIo => {
            // linux: megasas_build_ldio_fusion() with !fast_path_io.
            put16(frame, rc + ctx::VD_TGT_ID, req.device);
            let mut kind = MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO;
            if v2 {
                // raid == NULL: CPUSEL_0 (zero); then the non-FP arm.
                or16(
                    frame,
                    rc + ctx::REG_LOCK_FLAGS,
                    1 << MR_RAID_CTX_ROUTINGFLAGS_SQN_SHIFT,
                );
                or16(
                    frame,
                    rc + ctx::TYPE_NSEG,
                    1 << RAID_CONTEXT_NSEG_SHIFT
                        | (MPI2_TYPE_CUDA as u16) << RAID_CONTEXT_TYPE_SHIFT,
                );
            } else if generation.invader {
                // reg_lock_flags is REGION_TYPE_UNUSED without a map.
                kind = MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK;
                frame[rc + ctx::TYPE_NSEG] = MPI2_TYPE_CUDA | 1 << 4;
                frame[rc + ctx::REG_LOCK_FLAGS] =
                    MR_RL_FLAGS_GRANT_DESTINATION_CPU0 | MR_RL_FLAGS_SEQ_NUM_ENABLE;
            }
            // linux: timeout_value = raidMap.fpPdIoTimeoutSec: no map, 0.
            frame[hdr::FUNCTION] = function::LD_IO_REQUEST;
            put16(frame, scsi_io::off::DEV_HANDLE, req.device);
            (kind, 0)
        }
        Path::LdNonRw => {
            // linux: megasas_build_ld_nonrw_fusion() with !fp_possible.
            put16(frame, rc + ctx::VD_TGT_ID, req.device);
            frame[hdr::FUNCTION] = function::LD_IO_REQUEST;
            put16(frame, scsi_io::off::DEV_HANDLE, req.device);
            frame[scsi_io::off::LUN + 1] = req.lun;
            put16(frame, rc + ctx::TIMEOUT, req.timeout_s);
            (MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO, 0)
        }
        Path::PdFastPath => {
            // linux: megasas_build_syspd_fusion(.., true) without the JBOD
            // sequence map and without fast_path_io: DevHandle 0xFFFF.
            frame[scsi_io::off::LUN + 1] = req.lun;
            frame[rc + ctx::RAID_FLAGS] =
                MR_RAID_FLAGS_IO_SUB_TYPE_SYSTEM_PD << MR_RAID_CTX_RAID_FLAGS_IO_SUB_TYPE_SHIFT;
            put16(frame, rc + ctx::VD_TGT_ID, req.device);
            put16(frame, scsi_io::off::DEV_HANDLE, MR_DEVHANDLE_INVALID);
            frame[hdr::FUNCTION] = mpi2::function::SCSI_IO_REQUEST;
            let os = if req.timeout_s == 0 {
                0
            } else {
                req.timeout_s.saturating_add(1)
            };
            // linux: TYPE_DISK limits the timeout to 255.
            put16(frame, rc + ctx::TIMEOUT, os.min(255));
            if generation.invader {
                or16(
                    frame,
                    scsi_io::off::IO_FLAGS,
                    MPI25_SAS_DEVICE0_FLAGS_ENABLED_FAST_PATH,
                );
            }
            (MPI2_REQ_DESCRIPT_FLAGS_FP_IO, MR_DEVHANDLE_INVALID)
        }
    };
    // linux: megasas_make_sgl_fusion().
    let fast_path = u16::from_le_bytes([
        frame[scsi_io::off::IO_FLAGS],
        frame[scsi_io::off::IO_FLAGS + 1],
    ]) & MPI25_SAS_DEVICE0_FLAGS_ENABLED_FAST_PATH
        != 0;
    let chain_bytes = put_sgl(*generation, frame, chain, req.chain, segs, fast_path)?;
    let n = segs.len() as u16;
    if v2 {
        // linux: set_num_sge().
        frame[rc + ctx::NUM_SGE_V2] = n as u8;
        frame[rc + ctx::NUM_SGE_V2 + 1] |= ((n >> 8) & 0x0F) as u8;
    } else {
        frame[rc + ctx::NUM_SGE_V1] = n as u8;
        frame[rc + ctx::NUM_SGE_EXT_V1] = (n >> 8) as u8;
    }
    put16(frame, scsi_io::off::SGL_FLAGS, u16::from(mpi::ADDRESS_64));
    let control = match req.dir {
        Direction::Out => control::WRITE,
        Direction::In => control::READ,
        Direction::None => 0,
    };
    put32(frame, scsi_io::off::CONTROL, control);
    frame[scsi_io::off::SGL_OFFSET0] = (off::SGL / 4) as u8;
    put32(frame, scsi_io::off::SENSE_LOW, req.sense as u32);
    frame[scsi_io::off::SENSE_LENGTH] = SENSE_BUFFER_SIZE;
    Some(Encoded {
        kind,
        dev_handle,
        chain_bytes,
    })
}

/// How `megasas_make_sgl_fusion()` splits `n` entries: `(in the main
/// frame, in the chain frame)`. Past [`MAX_SGE_IN_MAIN`] the last main
/// slot becomes the chain element.
#[inline]
#[must_use]
pub const fn sgl_split(n: usize) -> (usize, usize) {
    if n > MAX_SGE_IN_MAIN {
        (MAX_SGE_IN_MAIN - 1, n - (MAX_SGE_IN_MAIN - 1))
    } else {
        (n, 0)
    }
}

/// `megasas_make_sgl_fusion()`: entries into the main frame; past
/// [`MAX_SGE_IN_MAIN`] the last main slot chains to `chain_addr`.
/// Returns the chain bytes written.
fn put_sgl(
    generation: FusionInfo,
    frame: &mut [u8; IO_FRAME_SIZE],
    chain: &mut [u8],
    chain_addr: u64,
    segs: &[Segment],
    fast_path: bool,
) -> Option<usize> {
    let n = segs.len();
    let (in_main, rest) = sgl_split(n);
    let chained = rest > 0;
    if rest * IEEE_SGE_BYTES > chain.len() {
        return None;
    }
    let eol = |i: usize| {
        if generation.invader && i + 1 == n {
            ieee::END_OF_LIST
        } else {
            0
        }
    };
    for (i, s) in segs[..in_main].iter().enumerate() {
        put_ieee_sge(
            frame,
            off::SGL + i * IEEE_SGE_BYTES,
            s.addr.0,
            s.len,
            eol(i),
        );
    }
    if !chained {
        return Some(0);
    }
    frame[hdr::CHAIN_OFFSET] = if generation.invader && fast_path {
        0
    } else {
        CHAIN_OFFSET_IO_REQUEST
    };
    let flags = if generation.invader {
        ieee::CHAIN_ELEMENT
    } else {
        ieee::CHAIN_ELEMENT | ieee::IOCPLBNTA_ADDR
    };
    put_ieee_sge(
        frame,
        off::SGL + in_main * IEEE_SGE_BYTES,
        chain_addr,
        (rest * IEEE_SGE_BYTES) as u32,
        flags,
    );
    chain[..rest * IEEE_SGE_BYTES].fill(0);
    for (j, s) in segs[in_main..].iter().enumerate() {
        put_ieee_sge(chain, j * IEEE_SGE_BYTES, s.addr.0, s.len, eol(in_main + j));
    }
    Some(rest * IEEE_SGE_BYTES)
}

/// `build_mpt_mfi_pass_thru()`: a request frame that hands the firmware
/// the MFI frame at `mfi` by an IEEE chain element.
#[must_use]
pub fn mfi_passthru(mfi: u64) -> [u8; IO_FRAME_SIZE] {
    let mut b = [0u8; IO_FRAME_SIZE];
    b[hdr::FUNCTION] = function::PASSTHRU_IO_REQUEST;
    b[scsi_io::off::SGL_OFFSET0] = (off::SGL / 4) as u8;
    b[hdr::CHAIN_OFFSET] = CHAIN_OFFSET_MFI_PTHRU;
    put_ieee_sge(
        &mut b,
        off::SGL,
        mfi,
        MFI_FRAME_SIZE,
        ieee::CHAIN_ELEMENT | ieee::IOCPLBNTA_ADDR,
    );
    b
}

/// The firmware's status for a completed request (`RaidContext.status`,
/// `ex_status`, `DataLength`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoStatus {
    /// `status` (an `MFI_STAT_*`).
    pub status: u8,
    /// `ex_status` (a SAM status).
    pub ex_status: u8,
    /// `DataLength`: bytes moved.
    pub data_length: u32,
}

impl IoStatus {
    /// Read from a request frame.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Self {
        Self {
            status: b.u8_at(off::RAID_CONTEXT + ctx::STATUS),
            ex_status: b.u8_at(off::RAID_CONTEXT + ctx::EX_STATUS),
            data_length: b.u32_at(scsi_io::off::DATA_LENGTH),
        }
    }
}

/// The `MPI2_IOC_INIT_REQUEST` values `megasas_ioc_init_fusion()` chooses;
/// the rest are MegaRAID constants ([`MPI2_HEADER_VERSION`],
/// [`MR_DEFAULT_NVME_PAGE_SHIFT`], [`IO_FRAME_SIZE`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FusionIocInit {
    /// `MsgFlags`: `IOCINIT_MSGFLAG_RDPQ_ARRAY_MODE` or 0.
    pub msg_flags: u8,
    /// `HostMSIxVectors`.
    pub msix_vectors: u8,
    /// `ReplyDescriptorPostQueueDepth`.
    pub reply_depth: u16,
    /// `SenseBufferAddressHigh`.
    pub sense_high: u32,
    /// `SystemRequestFrameBaseAddress`: SMID 0's frame.
    pub request_base: u64,
    /// `ReplyDescriptorPostQueueAddress`: the first reply queue, or the
    /// RDPQ array.
    pub reply_base: u64,
    /// `TimeStamp` (ms).
    pub timestamp: u64,
}

impl FusionIocInit {
    /// The full request.
    #[must_use]
    pub fn request(&self) -> IocInit {
        IocInit {
            msg_flags: self.msg_flags,
            msg_version: MPI2_VERSION,
            header_version: MPI2_HEADER_VERSION,
            host_page_size: MR_DEFAULT_NVME_PAGE_SHIFT,
            host_msix_vectors: self.msix_vectors,
            system_request_frame_size: (IO_FRAME_SIZE / 4) as u16,
            reply_descriptor_post_queue_depth: self.reply_depth,
            sense_buffer_address_high: self.sense_high,
            system_request_frame_base_address: self.request_base,
            reply_descriptor_post_queue_address: self.reply_base,
            time_stamp: self.timestamp,
            ..IocInit::default()
        }
    }

    /// Encode.
    #[must_use]
    pub fn to_bytes(&self) -> [u8; IOC_INIT_REQUEST_BYTES] {
        self.request().to_bytes()
    }

    /// Decode (for models); `None` unless it is an IOC INIT from a host
    /// driver with 256-byte frames.
    #[must_use]
    pub fn parse<B: ByteSource + ?Sized>(b: &B) -> Option<Self> {
        let r = IocInit::parse_host(b)?;
        if usize::from(r.system_request_frame_size) * 4 != IO_FRAME_SIZE {
            return None;
        }
        Some(Self {
            msg_flags: r.msg_flags,
            msix_vectors: r.host_msix_vectors,
            reply_depth: r.reply_descriptor_post_queue_depth,
            sense_high: r.sense_buffer_address_high,
            request_base: r.system_request_frame_base_address,
            reply_base: r.reply_descriptor_post_queue_address,
            timestamp: r.time_stamp,
        })
    }
}

/// `MFI_CAPABILITIES` bits `megasas_ioc_init_fusion()` sets.
pub mod caps {
    /// `support_fp_remote_lun`.
    pub const FP_REMOTE_LUN: u32 = 1 << 0;
    /// `support_additional_msix` (Invader and later).
    pub const ADDITIONAL_MSIX: u32 = 1 << 1;
    /// `support_max_255lds`.
    pub const MAX_255LDS: u32 = 1 << 3;
    /// `support_ndrive_r1_lb`.
    pub const NDRIVE_R1_LB: u32 = 1 << 4;
    /// `security_protocol_cmds_fw`.
    pub const SECURITY_PROTOCOL_CMDS_FW: u32 = 1 << 6;
    /// `support_ext_queue_depth`.
    pub const EXT_QUEUE_DEPTH: u32 = 1 << 7;
    /// `support_ext_io_size`.
    pub const EXT_IO_SIZE: u32 = 1 << 8;
    /// `support_fp_rlbypass`.
    pub const FP_RLBYPASS: u32 = 1 << 10;
    /// `support_qd_throttling`.
    pub const QD_THROTTLING: u32 = 1 << 11;
    /// `support_pd_map_target_id`.
    pub const PD_MAP_TARGET_ID: u32 = 1 << 12;
    /// `support_64bit_mode`.
    pub const MODE_64BIT: u32 = 1 << 13;
    /// `support_nvme_passthru`.
    pub const NVME_PASSTHRU: u32 = 1 << 14;
    /// `support_fw_exposed_dev_list`.
    pub const FW_EXPOSED_DEV_LIST: u32 = 1 << 15;
}

/// The driver capabilities `megasas_ioc_init_fusion()` announces, for a
/// generation with `control_64bit` memory and a chain frame of
/// `chain_frame` bytes.
#[must_use]
pub const fn driver_capabilities(generation: &FusionInfo, chain_frame: u32) -> u32 {
    let mut c = caps::FP_REMOTE_LUN
        | caps::MAX_255LDS
        | caps::NDRIVE_R1_LB
        | caps::SECURITY_PROTOCOL_CMDS_FW
        | caps::FP_RLBYPASS
        | caps::EXT_QUEUE_DEPTH
        | caps::QD_THROTTLING
        | caps::PD_MAP_TARGET_ID
        | caps::NVME_PASSTHRU
        | caps::FW_EXPOSED_DEV_LIST;
    if generation.invader {
        c |= caps::ADDITIONAL_MSIX;
    }
    if chain_frame > CHAIN_FRAME_BYTES as u32 {
        c |= caps::EXT_IO_SIZE;
    }
    if generation.control_64bit {
        c |= caps::MODE_64BIT;
    }
    c
}

/// The MFI INIT frame of `megasas_ioc_init_fusion()`: polled
/// (`cmd_status = 0xFF`, `DONT_POST`), the driver capabilities at `0x04`,
/// `queue_info_new_phys_addr` pointing at the IOC INIT request.
#[must_use]
pub fn ioc_init_frame(capabilities: u32, ioc_init: u64) -> [u8; 64] {
    use crate::wire::frame::{MfiStatus, cmd, flags, off as mfi};
    let mut b = [0u8; 64];
    b[mfi::CMD] = cmd::INIT;
    b[mfi::CMD_STATUS] = MfiStatus::INVALID_STATUS.0;
    put32(&mut b, 0x04, capabilities);
    put16(&mut b, mfi::FLAGS, flags::DONT_POST_IN_REPLY_QUEUE);
    // linux: replyqueue_mask stays 0 in latency performance mode.
    put32(&mut b, mfi::DATA_XFER_LEN, IOC_INIT_REQUEST_BYTES as u32);
    put32(&mut b, mfi::W18, ioc_init as u32);
    put32(&mut b, mfi::W1C, (ioc_init >> 32) as u32);
    b
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::quirks::{AdapterType, FusionInfo};
    use hw::BusAddr;
    use proptest::prelude::*;
    use scsi::Command;
    use std::vec;
    use std::vec::Vec;

    fn generation(a: AdapterType) -> FusionInfo {
        FusionInfo::of(a).unwrap()
    }

    fn req(cmd: Command, logical: bool) -> IoRequest {
        IoRequest {
            logical,
            device: 3,
            lun: 0,
            cdb: cmd.cdb,
            dir: cmd.direction,
            data_len: cmd.data_len,
            sense: 0x1_2345_6780,
            chain: 0x9000,
            timeout_s: 90,
        }
    }

    #[test]
    fn sizes_match_linux() {
        assert_eq!(MAX_SGE_IN_MAIN, 8);
        assert_eq!(MAX_SGE_IN_CHAIN, 64);
        assert_eq!(MAX_NUM_SGE, 64);
        assert_eq!(CHAIN_OFFSET_IO_REQUEST, 15);
        assert_eq!(CHAIN_OFFSET_MFI_PTHRU, 8);
        assert_eq!(reply_q_depth(1007), 2016);
        assert_eq!(reply_q_depth(1008), 2048);
        assert_eq!(reply_q_depth(15), 32);
        assert_eq!(FusionIocInit::parse(&[0u8; 0x48][..]), None);
    }

    #[test]
    fn descriptors() {
        let d = request(MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO, 3, 0x123, 7);
        assert_eq!(d.flags, 0xe);
        assert_eq!(d.encode(), 0x0007_0000_0123_030e);
        assert_eq!(RequestWord::decode(d.encode()), d);
        assert_eq!(request_kind(d), 7);
        assert_eq!(d.low(), 0x0123_030e);
        assert_eq!(host_index_write(10, 5, true), (Some(1), 0x0200_0005));
        assert_eq!(host_index_write(10, 5, false), (None, 0x0a00_0005));
    }

    #[test]
    fn ld_read_on_each_generation() {
        let r = req(Command::read10(8, 4, false, 512), true);
        let segs = [Segment::new(BusAddr(0x4000), 2048)];
        let mut f = [0u8; IO_FRAME_SIZE];
        let mut c = [0u8; CHAIN_FRAME_BYTES];
        let e = encode_io(&generation(AdapterType::Invader), &r, &segs, &mut f, &mut c).unwrap();
        assert_eq!(e.kind, MEGASAS_REQ_DESCRIPT_FLAGS_NO_LOCK);
        assert_eq!(f[hdr::FUNCTION], function::LD_IO_REQUEST);
        assert_eq!(f[off::RAID_CONTEXT], 0x12);
        assert_eq!(f[off::RAID_CONTEXT + ctx::REG_LOCK_FLAGS], 0x08);
        assert_eq!(f[off::RAID_CONTEXT + ctx::NUM_SGE_V1], 1);
        assert_eq!(ieee_sge(&f[..], off::SGL, 0), (0x4000, 2048, 0x40));
        assert_eq!(f[..].u32_at(scsi_io::off::SENSE_LOW), 0x2345_6780);
        assert_eq!(f[..].u32_at(scsi_io::off::CONTROL), control::READ);
        let e = encode_io(&generation(AdapterType::Aero), &r, &segs, &mut f, &mut c).unwrap();
        assert_eq!(e.kind, MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO);
        assert_eq!(f[..].u16_at(off::RAID_CONTEXT), 0x12);
        assert_eq!(f[..].u16_at(off::RAID_CONTEXT + ctx::REG_LOCK_FLAGS), 0x10);
        assert_eq!(f[off::RAID_CONTEXT + ctx::NUM_SGE_V2], 1);
        let e = encode_io(
            &generation(AdapterType::Thunderbolt),
            &r,
            &segs,
            &mut f,
            &mut c,
        )
        .unwrap();
        assert_eq!(e.kind, MEGASAS_REQ_DESCRIPT_FLAGS_LD_IO);
        assert_eq!(f[off::RAID_CONTEXT], 0);
        assert_eq!(ieee_sge(&f[..], off::SGL, 0).2, 0);
    }

    #[test]
    fn pd_fast_path_and_nonrw() {
        let mut f = [0u8; IO_FRAME_SIZE];
        let mut c = [0u8; CHAIN_FRAME_BYTES];
        let r = req(Command::write10(0, 1, false, 512), false);
        let e = encode_io(&generation(AdapterType::Ventura), &r, &[], &mut f, &mut c).unwrap();
        assert_eq!(
            (e.kind, e.dev_handle),
            (MPI2_REQ_DESCRIPT_FLAGS_FP_IO, 0xFFFF)
        );
        assert_eq!(f[hdr::FUNCTION], mpi2::function::SCSI_IO_REQUEST);
        assert_eq!(f[off::RAID_CONTEXT + ctx::RAID_FLAGS], 0x10);
        assert_eq!(f[..].u16_at(scsi_io::off::IO_FLAGS), 0x4000 | 0xa);
        assert_eq!(f[..].u16_at(off::RAID_CONTEXT + ctx::TIMEOUT), 91);
        let r = req(Command::inquiry(36), true);
        let e = encode_io(&generation(AdapterType::Invader), &r, &[], &mut f, &mut c).unwrap();
        assert_eq!(e.kind, MPI2_REQ_DESCRIPT_FLAGS_SCSI_IO);
        assert_eq!(f[hdr::FUNCTION], function::LD_IO_REQUEST);
        assert_eq!(f[..].u16_at(scsi_io::off::DEV_HANDLE), 3);
    }

    #[test]
    fn passthru_and_init() {
        let p = mfi_passthru(0x8000_0100);
        assert_eq!(p[hdr::FUNCTION], 0xF0);
        assert_eq!(p[hdr::CHAIN_OFFSET], 8);
        assert_eq!(ieee_sge(&p[..], off::SGL, 0), (0x8000_0100, 256, 0x83));
        let i = FusionIocInit {
            msg_flags: 1,
            msix_vectors: 4,
            reply_depth: 2032,
            sense_high: 1,
            request_base: 0x10_0000,
            reply_base: 0x20_0000,
            timestamp: 77,
        };
        assert_eq!(FusionIocInit::parse(&i.to_bytes()[..]), Some(i));
        // megasas_ioc_init_fusion()'s constants.
        let bytes = i.to_bytes();
        assert_eq!(&bytes[0x0c..0x10], &[0x00, 0x02, 0x00, 0x10]);
        assert_eq!(bytes[0x16], 12);
        assert_eq!(bytes[..].u16_at(0x1a), 64);
        let mut other_frames = bytes;
        other_frames[mpi2::ioc_init::off::SYSTEM_REQUEST_FRAME_SIZE] = 32;
        assert_eq!(FusionIocInit::parse(&other_frames[..]), None);
        let f = ioc_init_frame(0x1234, 0x5_0000_0040);
        assert_eq!(f[..].u32_at(0x18), 0x40);
        assert_eq!(f[..].u32_at(0x1c), 5);
        assert_eq!(f[..].u32_at(0x04), 0x1234);
        let g = generation(AdapterType::Aero);
        let caps = driver_capabilities(&g, 1024);
        assert_ne!(caps & caps::MODE_64BIT, 0);
        assert_eq!(caps & caps::EXT_IO_SIZE, 0);
        assert_eq!(
            driver_capabilities(&generation(AdapterType::Thunderbolt), 1024)
                & caps::ADDITIONAL_MSIX,
            0
        );
    }

    #[test]
    fn can_queue() {
        let inv = generation(AdapterType::Invader);
        assert_eq!(fusion_can_queue(1024, 928, &inv), (927, 1021));
        assert_eq!(fusion_can_queue(1024, 0, &inv), (1023, 0));
        assert_eq!(
            fusion_can_queue(5101, 928, &generation(AdapterType::Ventura)),
            (5100, 0)
        );
    }

    proptest! {
        /// Every segment lands in the frame or the chain, in order, with
        /// END_OF_LIST only on the last (Invader+), and a chain element
        /// exactly when the main frame overflows.
        #[test]
        fn sgl_holds_every_segment(n in 0usize..=MAX_NUM_SGE, g in 0usize..4, write in any::<bool>()) {
            let g = crate::quirks::FUSION_GENERATIONS[g];
            let segs: Vec<Segment> = (0..n).map(|i| Segment::new(BusAddr(0x1_0000_0000 + i as u64 * 0x1000), 512 + i as u32)).collect();
            let cmd = if write { Command::write16(9, n as u32, false, 512) } else { Command::read16(9, n as u32, false, 512) };
            let r = req(cmd, true);
            let mut f = [0u8; IO_FRAME_SIZE];
            let mut c = vec![0u8; CHAIN_FRAME_BYTES];
            let e = encode_io(&g, &r, &segs, &mut f, &mut c).unwrap();
            let chained = n > MAX_SGE_IN_MAIN;
            prop_assert_eq!(e.chain_bytes > 0, chained);
            let mut got = Vec::new();
            let main = if chained { MAX_SGE_IN_MAIN - 1 } else { n };
            for i in 0..main {
                got.push(ieee_sge(&f[..], off::SGL, i));
            }
            if chained {
                let (a, l, fl) = ieee_sge(&f[..], off::SGL, MAX_SGE_IN_MAIN - 1);
                prop_assert_eq!(a, 0x9000);
                prop_assert_eq!(l as usize, (n - main) * IEEE_SGE_BYTES);
                prop_assert_ne!(fl & ieee::CHAIN_ELEMENT, 0);
                for j in 0..n - main {
                    got.push(ieee_sge(&c[..], 0, j));
                }
            }
            prop_assert_eq!(got.len(), n);
            for (i, (a, l, fl)) in got.iter().enumerate() {
                prop_assert_eq!(*a, segs[i].addr.0);
                prop_assert_eq!(*l, segs[i].len);
                let last = i + 1 == n;
                prop_assert_eq!(*fl == ieee::END_OF_LIST, last && g.invader);
            }
            let count = if matches!(g.raid_context, RaidContext::V2) {
                usize::from(f[..].u16_at(off::RAID_CONTEXT + ctx::NUM_SGE_V2) & 0xfff)
            } else {
                usize::from(f[off::RAID_CONTEXT + ctx::NUM_SGE_V1]) | usize::from(f[off::RAID_CONTEXT + ctx::NUM_SGE_EXT_V1]) << 8
            };
            prop_assert_eq!(count, n);
        }

        /// Request descriptors round-trip through the posted word.
        #[test]
        fn request_descriptor_roundtrip(kind in 0u8..8, msix in any::<u8>(), smid in any::<u16>(), dh in any::<u16>()) {
            let d = request(kind, msix, smid, dh);
            prop_assert_eq!(RequestWord::decode(d.encode()), d);
            prop_assert_eq!(request_kind(d), kind);
        }
    }
}
