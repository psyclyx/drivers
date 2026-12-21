//! MFC mailbox ABI. Linux mfc_regs.h command and codec definitions,
//! mfc_core_hw_reg_api.c and mfc_buf.c context sizing.

use crate::{Invalid, Result, Unsupported};
use video::{Codec, Direction, Mode};

/// IP version field for the 16.6 register interface.
pub const IP_16_6: u32 = 0x1606_0000;
/// Firmware area reserved by the normal-world loader.
pub const FIRMWARE_BYTES: u32 = 0x10_0000;
/// System context bytes, rounded up to a 4 KiB page.
pub const SYSTEM_BYTES: u32 = 0x8000;
/// Maximum simultaneously open contexts supported by the firmware ABI.
pub const MAX_INSTANCES: usize = 32;

/// Host-to-RISC mailbox commands.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Command {
    /// Provide the common context and start system services.
    SysInit = 1,
    /// Create a codec instance.
    Open = 2,
    /// Parse or emit headers.
    Header = 3,
    /// Install working memory and picture layout.
    InitBuffers = 4,
    /// Process one access unit or picture.
    Frame = 5,
    /// Destroy a codec instance.
    Close = 6,
    /// Suspend firmware with contexts retained.
    Sleep = 7,
    /// Restore retained contexts.
    Wakeup = 8,
    /// Drain delayed output.
    Last = 9,
    /// Flush decoder reference pictures.
    FlushPictures = 10,
    /// Abort NAL processing.
    Abort = 11,
    /// Flush the firmware cache.
    FlushCache = 12,
    /// Switch to NAL queue operation.
    StartQueue = 13,
    /// Return to direct commands.
    StopQueue = 14,
    /// Transfer an instance between cores.
    Move = 19,
}
impl Command {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            1 => Self::SysInit,
            2 => Self::Open,
            3 => Self::Header,
            4 => Self::InitBuffers,
            5 => Self::Frame,
            6 => Self::Close,
            7 => Self::Sleep,
            8 => Self::Wakeup,
            9 => Self::Last,
            10 => Self::FlushPictures,
            11 => Self::Abort,
            12 => Self::FlushCache,
            13 => Self::StartQueue,
            14 => Self::StopQueue,
            19 => Self::Move,
            _ => return None,
        })
    }

    /// Hardware command with optional post-command cache maintenance.
    #[inline]
    pub const fn word(self, flush: bool) -> u32 {
        self as u32 | (flush as u32) << 16
    }

    /// Responses valid for this command. Error reports are handled
    /// separately. Queue startup itself has no direct response.
    pub const fn accepts(self, r: Reason) -> bool {
        match self {
            Self::Frame => matches!(
                r,
                Reason::Frame | Reason::Field | Reason::Slice | Reason::BufferFull
            ),
            Self::Last => matches!(
                r,
                Reason::SequenceEnd
                    | Reason::Frame
                    | Reason::Field
                    | Reason::Slice
                    | Reason::BufferFull
            ),
            Self::FlushCache => matches!(r, Reason::FlushCache),
            Self::StartQueue => matches!(r, Reason::QueueDone),
            Self::StopQueue => matches!(r, Reason::QueueStopped),
            _ => self as u32 == r as u32,
        }
    }
}

/// RISC-to-host mailbox completion codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u32)]
pub enum Reason {
    /// System initialization complete.
    SysInit = 1,
    /// Firmware assigned an instance ID.
    Open = 2,
    /// Sequence header completed.
    Header = 3,
    /// Buffers installed.
    InitBuffers = 4,
    /// Instance closed.
    Close = 6,
    /// Firmware asleep.
    Sleep = 7,
    /// Firmware resumed.
    Wakeup = 8,
    /// Complete sequence drained.
    SequenceEnd = 9,
    /// Decoder reference pictures flushed.
    FlushPictures = 10,
    /// NAL abort complete.
    Abort = 11,
    /// RISC firmware running.
    Firmware = 12,
    /// Frame complete.
    Frame = 13,
    /// Field complete.
    Field = 14,
    /// Slice complete.
    Slice = 15,
    /// Encoder stream buffer full.
    BufferFull = 16,
    /// At least one NAL queue response available.
    QueueDone = 17,
    /// Queue engine stopped.
    QueueStopped = 18,
    /// Instance move complete.
    Move = 19,
    /// Cache flushed.
    FlushCache = 20,
    /// Firmware rejected or failed a command.
    Error = 32,
}
impl Reason {
    /// Decode a hardware field.
    #[inline]
    pub const fn from_raw(value: u32) -> Option<Self> {
        Some(match value {
            1 => Self::SysInit,
            2 => Self::Open,
            3 => Self::Header,
            4 => Self::InitBuffers,
            6 => Self::Close,
            7 => Self::Sleep,
            8 => Self::Wakeup,
            9 => Self::SequenceEnd,
            10 => Self::FlushPictures,
            11 => Self::Abort,
            12 => Self::Firmware,
            13 => Self::Frame,
            14 => Self::Field,
            15 => Self::Slice,
            16 => Self::BufferFull,
            17 => Self::QueueDone,
            18 => Self::QueueStopped,
            19 => Self::Move,
            20 => Self::FlushCache,
            32 => Self::Error,
            _ => return None,
        })
    }
}

/// CODEC_TYPE value, without bit 16 requesting context clear.
pub const fn codec_id(mode: Mode) -> Result<u16> {
    Ok(match (mode.codec, mode.direction) {
        (Codec::H264, Direction::Decode) => 0,
        (Codec::H264, Direction::Encode) => 20,
        (Codec::H264Mvc, Direction::Decode) => 1,
        (Codec::Mpeg4, Direction::Decode) => 3,
        (Codec::Mpeg4, Direction::Encode) => 23,
        (Codec::Fimv1, Direction::Decode) => 4,
        (Codec::Fimv2, Direction::Decode) => 5,
        (Codec::Fimv3, Direction::Decode) => 6,
        (Codec::Fimv4, Direction::Decode) => 7,
        (Codec::H263, Direction::Decode) => 8,
        (Codec::H263, Direction::Encode) => 24,
        (Codec::Vc1Rcv, Direction::Decode) => 9,
        (Codec::Vc1, Direction::Decode) => 10,
        (Codec::Mpeg2, Direction::Decode) => 13,
        (Codec::Vp8, Direction::Decode) => 14,
        (Codec::Vp8, Direction::Encode) => 25,
        (Codec::Hevc, Direction::Decode) => 17,
        (Codec::Hevc, Direction::Encode) => 26,
        (Codec::Vp9, Direction::Decode) => 18,
        (Codec::Vp9, Direction::Encode) => 27,
        (Codec::Av1, Direction::Decode) => 19,
        (Codec::Bpg, Direction::Decode) => 32,
        (Codec::Bpg, Direction::Encode) => 33,
        _ => return Err(crate::Error::Unsupported(Unsupported::Codec)),
    })
}

/// Recover the elementary stream type and direction from a CODEC_TYPE ID.
pub const fn mode(id: u16) -> Option<Mode> {
    Some(match id {
        0 => Mode::decoder(Codec::H264),
        20 => Mode::encoder(Codec::H264),
        1 => Mode::decoder(Codec::H264Mvc),
        3 => Mode::decoder(Codec::Mpeg4),
        23 => Mode::encoder(Codec::Mpeg4),
        4 => Mode::decoder(Codec::Fimv1),
        5 => Mode::decoder(Codec::Fimv2),
        6 => Mode::decoder(Codec::Fimv3),
        7 => Mode::decoder(Codec::Fimv4),
        8 => Mode::decoder(Codec::H263),
        24 => Mode::encoder(Codec::H263),
        9 => Mode::decoder(Codec::Vc1Rcv),
        10 => Mode::decoder(Codec::Vc1),
        13 => Mode::decoder(Codec::Mpeg2),
        14 => Mode::decoder(Codec::Vp8),
        25 => Mode::encoder(Codec::Vp8),
        17 => Mode::decoder(Codec::Hevc),
        26 => Mode::encoder(Codec::Hevc),
        18 => Mode::decoder(Codec::Vp9),
        27 => Mode::encoder(Codec::Vp9),
        19 => Mode::decoder(Codec::Av1),
        32 => Mode::decoder(Codec::Bpg),
        33 => Mode::encoder(Codec::Bpg),
        _ => return None,
    })
}

/// Per-instance private context size rounded to a 4 KiB page.
/// linux: mfc.c mfc_ctx_buf_size and mfc_buf.c mfc_alloc_instance_context.
pub fn context_bytes(mode: Mode) -> Result<u32> {
    codec_id(mode)?;
    Ok(match (mode.direction, mode.codec) {
        (Direction::Decode, Codec::H264 | Codec::H264Mvc | Codec::Hevc | Codec::Bpg) => 0x20_0000,
        (Direction::Decode, Codec::Av1) | (Direction::Encode, Codec::H264) => 0x1_9000,
        (Direction::Decode, _) => 0xf000,
        (Direction::Encode, _) => 0xd000,
    })
}

/// 250 ms in cycles at a supplied frequency in kHz. Zero selects
/// Linux's conservative fallback when clock telemetry is unavailable.
#[inline]
pub fn frame_timeout(khz: u32) -> Result<u32> {
    if khz == 0 {
        return Ok(200_000_000);
    }
    khz.checked_mul(250)
        .ok_or_else(|| Invalid::Frequency.into())
}

/// Firmware identity observed after SYS_INIT.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Firmware {
    /// Hardware interface version.
    pub ip: u32,
    /// Firmware build and release type.
    pub build: u32,
}

impl Firmware {
    /// Packed YYMMDD build date.
    #[inline]
    pub const fn date(self) -> u32 {
        self.build & 0xff_ffff
    }
    /// D, E or normal firmware family.
    #[inline]
    pub const fn family(self) -> u8 {
        match (self.build >> 24) as u8 {
            v @ (b'D' | b'E') => v,
            _ => b'N',
        }
    }
}

hw::flags! {
    /// Firmware and platform capabilities selected by the embedder.
    pub struct Features(u32) {
        /// Firmware clears instance memory during open.
        MEM_CLEAR=0,"mem_clear";
        /// Poll the direct-command ready bit.
        WAIT_READY=1,"wait_fw_status";
        /// Hardware command and completion rings.
        NAL_QUEUE=2,"nal_q";
        /// Poll the NAL engine ready bit.
        WAIT_QUEUE=3,"wait_nalq_status";
        /// Use the VP9 alignment mode on decoder initialization.
        VP9_STRIDE=4,"vp9_stride_align";
        /// Prefer 16-bit words for 10-bit decoder output.
        P010=5,"P010_decoding";
        /// 10-bit source and destination surfaces.
        TEN_BIT=6,"support_10bit";
        /// 4:2:2 YUV surfaces.
        CHROMA_422=7,"support_422";
        /// RGB encoder input.
        RGB=8,"support_rgb";
        /// Lossless Samsung block compression.
        SBWC=9,"support_sbwc";
        /// Lossy compressed encoder input.
        SBWCL=10,"support_sbwcl";
        /// AV1 decoder support.
        AV1=11,"support_av1_dec";
        /// Decoder content light and mastering display reports.
        STATIC_HDR_DEC=12,"static_info_dec";
        /// Encoder static HDR metadata.
        STATIC_HDR_ENC=13,"static_info_enc";
        /// Register-carried HDR10+ metadata.
        DYNAMIC_HDR=14,"hdr10_plus";
        /// Metadata DMA interface.
        METADATA=15,"metadata_interface";
        /// Supplemental data in a metadata buffer.
        FULL_HDR=16,"hdr10_plus_full";
        /// AV1 film grain parameters.
        FILM_GRAIN=17,"av1_film_grain";
        /// Decoded video color description.
        COLOR_DEC=18,"color_aspect_dec";
        /// Encoded video color description.
        COLOR_ENC=19,"color_aspect_enc";
        /// Report the average quantizer per encoded picture.
        AVERAGE_QP=20,"average_qp";
        /// Use the encoder timestamp delta register.
        TIME_DELTA=21,"enc_ts_delta";
        /// Support minimum bit count control.
        MIN_BITS=22,"enc_min_bit_cnt";
        /// Frame control supports forced IDR.
        IDR_FLAG=23,"enc_idr_flag";
        /// Black bar detection during decode.
        BLACK_BAR=24,"black_bar";
        /// Support encoder sub-GOP control.
        SUB_GOP=25,"enc_sub_gop";
        /// Support minimum quality mode.
        MIN_QUALITY=26,"min_quality_mode";
        /// Support encoder motion search mode.
        MV_SEARCH=27,"mv_search_mode";
        /// HEVC picture output flag.
        PIC_OUTPUT=28,"hevc_pic_output_flag";
        /// Query encoder picture capability flag.
        ENC_CAPABILITY=29,"enc_capability";
        /// Firmware selects the RGB conversion matrix.
        RGB_CSC=30,"enc_rgb_csc_by_fw";
    }
}

impl Features {
    /// Apply caller-supplied firmware date requirements to requested
    /// capabilities. Multiple floors for a feature all apply.
    pub fn supported(self, firmware: Firmware, floors: &[(Self, u32)]) -> Self {
        let mut result = self;
        for &(flags, minimum) in floors {
            if firmware.date() < minimum {
                result = result.without(flags);
            }
        }
        result
    }
}

/// Error and warning halves of ERROR_CODE, shared by both transports.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Status(pub u32);
impl Status {
    /// Command or decode error.
    pub const fn error(self) -> u16 {
        self.0 as u16
    }
    /// Warning or display error.
    pub const fn warning(self) -> u16 {
        (self.0 >> 16) as u16
    }
    /// Hardware watchdog or undefined firmware exception.
    pub const fn fatal(self) -> bool {
        matches!(self.error(), 140..=142 | 145)
    }
    /// Insufficient display, motion or scratch space.
    pub const fn insufficient(self) -> bool {
        matches!(self.error(), 33 | 57 | 58 | 60 | 62)
    }
}
