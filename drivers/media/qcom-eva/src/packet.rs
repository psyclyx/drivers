//! Packets of the vision engine firmware.
//!
//! One queue entry is one packet. Its first word is the length in bytes, the
//! second one the type.
//!
//! linux: `cvp_hfi_v2.h`, `hfi_packetization.c` and `hfi_response_handler.c`.
use crate::{Fault, Invalid};
use vidc_hfi::Error as Wire;

/// Words of the header in front of every session command.
pub const HEADER: usize = 16;
/// Words of one buffer description.
pub const DESCRIPTOR: usize = 12;
/// Longest host packet in words, `MAX_HFI_PKT_SIZE`.
pub const PACKET_WORDS: usize = 600;
/// Longest firmware message in bytes, `CVP_IFACEQ_VAR_HUGE_PKT_SIZE`.
pub const MESSAGE_BYTES: usize = 12 * 1024;
/// Most buffers in one packet, `MAX_FRAME_BUFFER_NUMS`.
pub const MAX_BUFFERS: usize = 40;
/// Scratch memory of the firmware for each parallel frame, `ARP_BUF_SIZE`.
pub const SCRATCH_BYTES: u32 = 204_800;
/// Most frames one session works on at a time.
pub const MAX_CONCURRENCY: u8 = 16;
/// First transaction number. Linux keeps smaller ones for buffer tables.
pub(crate) const FIRST_JOB: u64 = 0x200;

/// Packet numbers.
#[allow(missing_docs, reason = "names follow the vendor header")]
pub mod id {
    pub const SYS_INIT: u32 = 0x0110_1001;
    pub const SYS_PC_PREP: u32 = 0x0110_1002;
    pub const SYS_SET_RESOURCE: u32 = 0x0110_1003;
    pub const SYS_SET_PROPERTY: u32 = 0x0110_1006;
    pub const SYS_GET_PROPERTY: u32 = 0x0110_1007;
    pub const SYS_SESSION_INIT: u32 = 0x0110_1008;
    pub const SYS_SESSION_END: u32 = 0x0110_100a;
    pub const SYS_SESSION_ABORT: u32 = 0x0110_100f;

    pub const SET_BUFFERS: u32 = 0x0120_1001;
    pub const SET_PERSIST: u32 = 0x0120_1002;
    pub const RELEASE_BUFFERS: u32 = 0x0120_1004;
    pub const START: u32 = 0x0120_1005;
    pub const STOP: u32 = 0x0120_1006;
    pub const FLUSH: u32 = 0x0120_1007;
    pub const CONFIG: u32 = 0x0120_2000;
    pub const FRAME: u32 = 0x0120_3000;

    pub const MSG_INIT_DONE: u32 = 0x0210_1001;
    pub const MSG_SESSION_INIT_DONE: u32 = 0x0210_1006;
    pub const MSG_SESSION_END_DONE: u32 = 0x0210_100a;
    pub const MSG_PROPERTY_INFO: u32 = 0x0210_100d;
    pub const MSG_SESSION_ABORT_DONE: u32 = 0x0210_100f;
    pub const MSG_SET_BUFFERS: u32 = 0x0220_1001;
    pub const MSG_RELEASE_BUFFERS: u32 = 0x0220_1004;
    pub const MSG_START: u32 = 0x0220_1005;
    pub const MSG_STOP: u32 = 0x0220_1006;
    pub const MSG_FLUSH: u32 = 0x0220_1007;
    pub const MSG_EVENT: u32 = 0x0220_1009;
    pub const MSG_FRAME: u32 = 0x0220_3000;

    pub const DEBUG_CONFIG: u32 = 1;
    pub const IDLE_INDICATOR: u32 = 4;
    pub const POWER_PLANE: u32 = 5;
    pub const UBWC_CONFIG: u32 = 7;
    pub const FIRMWARE_VERSION: u32 = 0xb;

    pub const EVENT_SYSTEM: u32 = 1;
    pub const EVENT_SESSION: u32 = 2;

    pub const ERR_INVALID_SCALE: u32 = 0x1012;
    pub const ERR_UPSCALE: u32 = 0x1013;
    pub const ERR_ABORTED: u32 = 0x1017;
    pub const ERR_FLUSHED: u32 = 0x101b;
    pub const ERR_HANG: u32 = 0x101e;
}

/// Function of the engine a client may use. The value is the number in the
/// frame commands and their replies.
/// linux: `cvp_hfi_defs_v2` in `msm_cvp_platform.c`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u32)]
pub enum Feature {
    /// Pyramid and feature extraction.
    Fpx = 1,
    /// Normalized cross correlation.
    Ncc = 2,
    /// Depth from stereo.
    Dfs = 3,
    /// Connected regions.
    Blob = 4,
    /// Feature descriptors.
    Descriptor = 5,
    /// Descriptor matching.
    Match = 6,
    /// Learned landmark detection.
    Dlfl = 12,
    /// Learned object detection.
    Dlfd = 13,
    /// Iterative optical flow.
    Itof = 14,
    /// Motion estimation alone.
    DmeOnly = 15,
    /// Motion estimation with motion maps.
    Dmm = 17,
    /// Region growing.
    Rge = 18,
    /// Semi-global optical flow.
    SgmOf = 21,
    /// Local motion estimation.
    Lme = 22,
    /// Global motion estimation.
    Gme = 23,
    /// Pyramid and corner detection.
    PysHcd = 24,
    /// Descriptor calculation.
    Dc = 25,
    /// Descriptor calculation and matching.
    Dcm = 27,
    /// Warp with cross correlation.
    WarpNcc = 28,
    /// Spatial statistics.
    Spstat = 29,
    /// Scaling.
    Scaler = 30,
    /// Image warp.
    Warp = 31,
}
impl Feature {
    /// All of them.
    pub const ALL: [Self; 22] = [
        Self::Fpx,
        Self::Ncc,
        Self::Dfs,
        Self::Blob,
        Self::Descriptor,
        Self::Match,
        Self::Dlfl,
        Self::Dlfd,
        Self::Itof,
        Self::DmeOnly,
        Self::Dmm,
        Self::Rge,
        Self::SgmOf,
        Self::Lme,
        Self::Gme,
        Self::PysHcd,
        Self::Dc,
        Self::Dcm,
        Self::WarpNcc,
        Self::Spstat,
        Self::Scaler,
        Self::Warp,
    ];
    /// Frame command.
    pub const fn frame(self) -> u32 {
        id::FRAME + self as u32
    }
    /// Reply to a frame command.
    pub const fn reply(self) -> u32 {
        id::MSG_FRAME + self as u32
    }
    /// Configuration command. The two vendor lists order the last entries
    /// differently.
    pub const fn config(self) -> u32 {
        id::CONFIG
            + match self {
                Self::PysHcd => 30,
                Self::Dc | Self::Dcm | Self::WarpNcc | Self::Spstat | Self::Scaler => {
                    self as u32 - 1
                }
                _ => self as u32,
            }
    }
}

/// What a client packet does.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Set a function up. Allowed before [`crate::Operation::Start`].
    Config(Feature),
    /// Process one frame.
    Frame(Feature),
    /// Hand over memory that a function keeps until the session closes.
    Persist,
}
impl Kind {
    /// Packet type.
    pub const fn code(self) -> u32 {
        match self {
            Self::Config(f) => f.config(),
            Self::Frame(f) => f.frame(),
            Self::Persist => id::SET_PERSIST,
        }
    }
}

/// Address and length of one buffer as the device sees it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub(crate) struct Descriptor {
    pub(crate) address: u32,
    pub(crate) bytes: u32,
}
impl Descriptor {
    // Fences, checksums and flags stay zero. Context bank zero is the
    // non-secure one. linux: msm_cvp_get_cb
    pub(crate) const fn words(self) -> [u32; DESCRIPTOR] {
        let mut words = [0; DESCRIPTOR];
        words[0] = self.address;
        words[1] = self.bytes;
        words
    }
}

/// Length check of a client packet: all descriptors lie inside the payload.
/// linux: `is_buf_param_valid`.
pub(crate) const fn layout(payload: usize, at: usize, buffers: usize) -> Result<usize, Invalid> {
    if payload > PACKET_WORDS - HEADER || buffers > MAX_BUFFERS {
        return Err(Invalid::Packet);
    }
    if buffers != 0 && (at > payload || payload - at < buffers * DESCRIPTOR) {
        return Err(Invalid::Packet);
    }
    Ok(HEADER + payload)
}

/// Header of a session command. linux: `struct cvp_hfi_header_type`.
pub(crate) const fn header(
    code: u32,
    session: u32,
    words: usize,
    job: u64,
    transaction: u64,
    stream: u32,
) -> [u32; HEADER] {
    let mut h = [0; HEADER];
    h[0] = 4 * words as u32;
    h[1] = code;
    h[2] = session;
    h[8] = job as u32;
    h[9] = (job >> 32) as u32;
    h[10] = transaction as u32;
    h[11] = (transaction >> 32) as u32;
    h[14] = stream;
    h
}

/// Firmware message with a checked length.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Message<'a> {
    Init {
        error: u32,
    },
    Version(&'a [u32]),
    /// Reply to a command of the session lifecycle.
    Done {
        code: u32,
        session: u32,
        error: u32,
    },
    /// Reply to a client packet.
    Reply {
        session: u32,
        reply: Reply,
    },
    SystemError(u32),
    SessionError {
        session: u32,
        error: u32,
    },
    /// Nothing the driver acts on.
    Other,
}
/// Reply to a client packet.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Reply {
    /// Message type, for a frame [`Feature::reply`].
    pub code: u32,
    /// Submission it answers.
    pub job: Job,
    /// Zero for success, else a number of the vendor header.
    pub error: u32,
    /// Transaction number the client sent.
    pub transaction: u64,
    /// Stream number the client sent.
    pub stream: u32,
}
/// Handle of one submission. Never reused by a controller.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Job(pub(crate) u64);
impl Job {
    /// Number in the firmware messages.
    pub const fn raw(self) -> u64 {
        self.0
    }
}

const fn wide(words: &[u32], at: usize) -> u64 {
    words[at] as u64 | (words[at + 1] as u64) << 32
}
impl<'a> Message<'a> {
    /// The lengths are the ones the vendor response handler asks for.
    pub(crate) fn parse(words: &'a [u32]) -> Result<Self, Fault> {
        let short = Fault::Packet(Wire::Length);
        let [_, code, rest @ ..] = words else {
            return Err(short);
        };
        let need = |n: usize| (words.len() >= n).then_some(()).ok_or(short);
        Ok(match *code {
            id::MSG_INIT_DONE => {
                need(4)?;
                Self::Init { error: words[2] }
            }
            id::MSG_PROPERTY_INFO => {
                need(4)?;
                match rest {
                    [1, id::FIRMWARE_VERSION, text @ ..] => Self::Version(text),
                    _ => Self::Other,
                }
            }
            id::MSG_EVENT => {
                need(6)?;
                match words[3] {
                    id::EVENT_SYSTEM => Self::SystemError(words[4]),
                    id::EVENT_SESSION
                        if !matches!(words[4], id::ERR_INVALID_SCALE | id::ERR_UPSCALE) =>
                    {
                        Self::SessionError {
                            session: words[2],
                            error: words[4],
                        }
                    }
                    _ => Self::Other,
                }
            }
            id::MSG_SESSION_INIT_DONE
            | id::MSG_SESSION_END_DONE
            | id::MSG_SESSION_ABORT_DONE
            | id::MSG_SET_BUFFERS
            | id::MSG_RELEASE_BUFFERS
            | id::MSG_START
            | id::MSG_STOP
            | id::MSG_FLUSH => {
                need(match *code {
                    id::MSG_SESSION_INIT_DONE => 5,
                    id::MSG_SESSION_END_DONE | id::MSG_SESSION_ABORT_DONE => 4,
                    id::MSG_SET_BUFFERS | id::MSG_RELEASE_BUFFERS => 15,
                    _ => 14,
                })?;
                Self::Done {
                    code: *code,
                    session: words[2],
                    error: words[3],
                }
            }
            code if code >> 20 == 0x022 => {
                need(HEADER + 1)?;
                Self::Reply {
                    session: words[2],
                    reply: Reply {
                        code,
                        job: Job(wide(words, 8)),
                        error: words[HEADER],
                        transaction: wide(words, 10),
                        stream: words[14],
                    },
                }
            }
            _ => Self::Other,
        })
    }
}
